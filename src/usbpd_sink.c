/*
 * pd.c - passive USB-PD sniffer on the CH32X035 hardware PD PHY.
 *
 * Structure mirrors the WCH EVT USBPD example for the register-level setup
 * (the only trustworthy source for this peripheral), but strips it to receive
 * only: no CC_PD/CC_PU terminations, so the meter stays invisible on the CC
 * line. The ISR does the minimum - copy the raw frame into a ring and re-arm;
 * all decoding runs in pd_poll() from the main loop, next to the CDC pump.
 *
 * TWO THINGS ARE HARDWARE-UNCERTAIN until measured on a live negotiation, and
 * the `pd` counters exist to settle them the way the i2c counters settled that
 * bus, not by argument:
 *   1. Passive RX: that the PHY receives BMC with the comparator alone and no
 *      termination. The comparator is independent of the Rd/Rp resistors, so
 *      this should hold - but rx_msgs climbing is the proof.
 *   2. CC-line auto-select: we pick the active line by comparator voltage and
 *      lock on whichever yields valid SOP0 frames. If orientation detection is
 *      wrong, rx_msgs stays zero on a known-good negotiation.
 */
#include "usbpd_sink.h"
#include "ch32x035_usbpd.h"
#include "ch32x035_gpio.h"
#include "ch32x035_rcc.h"
#include <string.h>
#include "debug.h"

/* Stub — no Rd hardware. Passive sniffing works; pd_request/pd_sink_hold
 * will not present Rd, so the source won't apply VBUS on our behalf. */
void cc_rd_set(bool on)     { (void)on; }
bool cc_rd_get(void)        { return false; }
bool cc_rd_latched_ignition(void) { return false; }

/* DMA target for the PHY. Word-aligned; 34 = 30-byte max PD payload + slack. */
static __attribute__((aligned(4))) uint8_t pd_rx_buf[34];

/* Capture ring: raw frames handed from ISR to pd_poll(). */
#define PD_SLOTS 8
#define PD_SLOT_LEN 34
static volatile uint8_t  cap_buf[PD_SLOTS][PD_SLOT_LEN];
static volatile uint8_t  cap_len[PD_SLOTS];
static volatile uint8_t  cap_head, cap_tail;

static pd_state_t st;
static bool pd_stream;
static uint8_t  cc_sel;        /* 0 = CC1, 1 = CC2, 0xFF = not locked */
static uint32_t last_rx_ms;    /* for the orientation retry timer */

/*
 * Active-sink mode. Passive by default (pd_active = false) - the meter is an
 * invisible tap. pd_request() flips this on to negotiate as a sink, which is
 * a different electrical animal: it presents Rd on CC and MUST answer every
 * received message with a GoodCRC inside ~1 ms or the source retries and hard-
 * resets. That real-time GoodCRC is done from the ISR, exactly as the WCH EVT
 * sink does it. Only correct when the meter is the sole sink (charger on the
 * measured port, meter powered from the data port, nothing downstream).
 */
static volatile bool    pd_active;
/*
 * Set only across pd_request()'s blocking negotiation, which owns line
 * selection while it runs. The orientation search below must stand down for
 * that, but NOT for the whole of active mode - see the note there.
 */
static volatile bool    pd_in_request;
/* Bumped on every decoded Source_Capabilities. A Request is only legal as an
 * answer to one, so what matters is that a new advert ARRIVED, not that we
 * happen to hold a PDO list from earlier. */
static volatile uint32_t caps_seq;
static volatile uint8_t pd_tx_id;               /* our outgoing MessageID */
static volatile uint8_t pd_last_ctrl;           /* last control type, for the FSM */
static __attribute__((aligned(4))) uint8_t pd_tx_buf[34];
static __attribute__((aligned(4))) uint8_t pd_ack_buf[4];




static volatile uint32_t g_ms;

void TIM2_UP_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void ticks_init(void)
{
    TIM_TimeBaseInitTypeDef tb = {0};

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_DeInit(TIM2);
    tb.TIM_Period        = 1000 - 1;                       /* 1 ms */
    tb.TIM_Prescaler     = (SystemCoreClock / 1000000) - 1; /* 1 MHz tick */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &tb);

    TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);
    NVIC_EnableIRQ(TIM2_UP_IRQn);
    TIM_Cmd(TIM2, ENABLE);
}

uint32_t millis(void)
{
    return g_ms;
}

/*
 * Microsecond clock, assembled from the millisecond counter and TIM2's own
 * count. TIM2 already runs at 1 MHz with a period of 1000, so CNT *is* the
 * microsecond offset inside the current millisecond - no second timer needed.
 *
 * The two halves have to agree, and they can disagree in two different ways:
 *
 *   - g_ms changes between the two reads, so CNT belongs to the next
 *     millisecond. Caught by re-reading g_ms.
 *   - TIM2 wrapped but TIM2_UP_IRQHandler has not run yet (interrupts masked
 *     elsewhere), so CNT restarted from zero while g_ms is still one short.
 *     g_ms looks perfectly stable here, so only the pending update flag
 *     reveals it. Missing this case returns a timestamp about 1 ms in the
 *     past, and a stream timestamped that way tears on every wrap.
 *
 * The flag is read straight from INTFR rather than through TIM_GetITStatus():
 * this sits in the per-sample path at ~4 kHz, and the profiler already found
 * timer access on this core expensive enough to notice.
 *
 * The loop needs interrupts enabled to make progress, which holds for every
 * caller (the acquisition loop and the shell).
 */

 
uint32_t micros(void)
{
    uint32_t ms, cnt;

    do {
        ms  = g_ms;
        cnt = TIM2->CNT;
    } while (ms != g_ms || (TIM2->INTFR & TIM_IT_Update) != 0);

    return ms * 1000u + cnt;
}

void TIM2_UP_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET) {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
        g_ms++;
    }
}

/* millis() and the SDK microsecond delay. */
extern uint32_t millis(void);
extern void Delay_Us(uint32_t n);

/* ---- PHY control ---- */

static void pd_arm_rx(void)
{
    USBPD->CONFIG |= PD_ALL_CLR;
    USBPD->CONFIG &= (uint16_t)~PD_ALL_CLR;
    USBPD->CONFIG |= IE_RX_ACT | IE_RX_RESET | PD_DMA_EN;
    USBPD->DMA = (uint32_t)(uint8_t *)pd_rx_buf;
    USBPD->CONTROL &= (uint16_t)~PD_TX_EN;      /* never transmit */
    USBPD->BMC_CLK_CNT = UPD_TMR_RX_48M;
    USBPD->CONTROL |= BMC_START;
}

/*
 * Point the receiver at one CC line. Comparator only, in every mode: Rd is not
 * the PHY's job on this board. The peripheral's internal CC_PD was measured on
 * hardware and does not pull CC down at all, so presenting a sink goes through
 * the v4 discrete 5.1k and its NMOS instead - see cc_rd_set() in board.c.
 */
static void pd_select_cc(uint8_t line)
{
    uint16_t term = CC_CMP_66;
    if (line == 0) {
        USBPD->PORT_CC1 = term;
        USBPD->PORT_CC2 = 0;
        USBPD->CONFIG &= (uint16_t)~CC_SEL;
    } else {
        USBPD->PORT_CC1 = 0;
        USBPD->PORT_CC2 = term;
        USBPD->CONFIG |= CC_SEL;
    }
    cc_sel = line;
    pd_arm_rx();
}

/*
 * Blocking transmit of one SOP0 frame. Mirrors the EVT PD_Phy_SendPack with
 * wait: drive CC low-voltage-enable on the active line, clock out, wait
 * IF_TX_END, then return the PHY to receive. Called with the PD IRQ disabled
 * by the caller so it does not race the auto-GoodCRC path.
 */
static void pd_tx_blocking(const uint8_t *buf, uint8_t len)
{
    if (cc_sel)
        USBPD->PORT_CC2 |= CC_LVE;
    else
        USBPD->PORT_CC1 |= CC_LVE;

    USBPD->BMC_CLK_CNT = UPD_TMR_TX_48M;
    USBPD->DMA = (uint32_t)(uint8_t *)buf;
    USBPD->TX_SEL = UPD_SOP0;
    USBPD->BMC_TX_SZ = len;
    USBPD->CONTROL |= PD_TX_EN;
    USBPD->STATUS &= BMC_AUX_INVALID;
    USBPD->CONTROL |= BMC_START;

    /* A 6-byte frame at ~300 kbps BMC is ~200 us; bound the wait generously. */
    uint32_t guard = 100000;
    while (!(USBPD->STATUS & IF_TX_END) && --guard)
        ;
    USBPD->STATUS |= IF_TX_END;

    if (cc_sel)
        USBPD->PORT_CC2 &= (uint16_t)~CC_LVE;
    else
        USBPD->PORT_CC1 &= (uint16_t)~CC_LVE;

    pd_arm_rx();
}

void pd_init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_USBPD, ENABLE);

    GPIO_InitTypeDef gi = {0};
    gi.GPIO_Pin   = GPIO_Pin_14 | GPIO_Pin_15;
    gi.GPIO_Speed = GPIO_Speed_50MHz;
    gi.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOC, &gi);

    /* High-threshold input + 3.3 V PHY, per the EVT init. HVT is what makes
     * the CC inputs tolerate VCONN (up to 5.5 V on the unused line). */
    AFIO->CTLR |= USBPD_IN_HVT | USBPD_PHY_V33;

    memset(&st, 0, sizeof(st));
    st.cc = "-";
    cc_sel = 0xFF;
    cap_head = cap_tail = 0;

    NVIC_EnableIRQ(USBPD_IRQn);

    /* Start on CC1; pd_poll() flips to CC2 if it stays silent. */
    pd_select_cc(0);
    last_rx_ms = millis();
}

/* ---- ISR: capture only ---- */

void USBPD_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void USBPD_IRQHandler(void)
{
    uint16_t sr = USBPD->STATUS;

    if (sr & IF_RX_RESET) {
        USBPD->STATUS |= IF_RX_RESET;       /* hard/soft reset seen on the wire */
        pd_arm_rx();
        return;
    }

    if (sr & IF_RX_ACT) {
        USBPD->STATUS |= IF_RX_ACT;

        /* SOP0 only (charger<->sink). Cable-plug SOP'/SOP'' are ignored for
         * now. A GoodCRC is a bare 6-byte frame; keep it - it carries the
         * message-ID cadence - but the decoder will label it. */
        if ((USBPD->STATUS & MASK_PD_STAT) == PD_RX_SOP0) {
            uint16_t n = USBPD->BMC_BYTE_CNT;
            bool is_goodcrc = (n == 6) && ((pd_rx_buf[0] & 0x1F) == DEF_TYPE_GOODCRC);

            if (n >= 2 && n <= PD_SLOT_LEN) {
                uint8_t next = (uint8_t)((cap_head + 1) % PD_SLOTS);
                if (next != cap_tail) {
                    for (uint16_t i = 0; i < n; i++)
                        cap_buf[cap_head][i] = pd_rx_buf[i];
                    cap_len[cap_head] = (uint8_t)n;
                    cap_head = next;
                } else {
                    st.rx_errors++;         /* ring full: main loop behind */
                }
            } else {
                st.rx_errors++;
            }

            /*
             * Active mode: answer everything except a GoodCRC with a GoodCRC,
             * echoing the sender's MessageID, within the ~1 ms deadline. This
             * is the hard real-time obligation of an active sink; a passive
             * tap must NOT do it (it would inject packets into someone else's
             * negotiation). 30 us settling matches the EVT timing.
             */
            if (pd_active && n >= 6 && !is_goodcrc) {
                Delay_Us(30);
                pd_ack_buf[0] = 0x41;                     /* GoodCRC, PD2.0 */
                pd_ack_buf[1] = (uint8_t)(pd_rx_buf[1] & 0x0E);   /* echo ID */
                pd_tx_blocking(pd_ack_buf, 2);
                return;                                   /* pd_tx re-armed RX */
            }
        }
        pd_arm_rx();
    }
}

/* ---- decoding (main loop) ---- */

static void decode_pdo(uint32_t pdo, pd_pdo_t *out)
{
    out->raw = pdo;
    switch (pdo >> 30) {
    case 0: /* fixed */
        out->kind = 0;
        out->v_mv = ((pdo >> 10) & 0x3FF) * 50u;
        out->i_ma = (pdo & 0x3FF) * 10u;
        out->v_min_mv = out->v_mv;
        break;
    case 3: /* APDO */
        if (((pdo >> 28) & 0x3) == 0) {        /* PPS / SPR AVS */
            out->kind = 3;
            out->v_mv = ((pdo >> 17) & 0xFF) * 100u;
            out->v_min_mv = ((pdo >> 8) & 0xFF) * 100u;
            out->i_ma = (pdo & 0x7F) * 50u;
        } else {
            out->kind = 3; out->v_mv = out->v_min_mv = out->i_ma = 0;
        }
        break;
    case 2: out->kind = 2; out->v_mv = out->v_min_mv = out->i_ma = 0; break;
    default: out->kind = 1; out->v_mv = out->v_min_mv = out->i_ma = 0; break;
    }
}

/* Small integer -> string helpers, no printf on this path either. */
static char *u(char *p, uint32_t v)
{
    char t[10]; uint8_t n = 0;
    do { t[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (n) *p++ = t[--n];
    return p;
}
static char *s(char *p, const char *z) { while (*z) *p++ = *z++; return p; }
/* millivolts -> "V.mmm" */
static char *mv(char *p, uint32_t m)
{
    p = u(p, m / 1000); *p++ = '.';
    uint32_t f = m % 1000;
    *p++ = (char)('0' + f / 100); *p++ = (char)('0' + (f / 10) % 10);
    *p++ = (char)('0' + f % 10);
    return p;
}

static void emit(const char *line)
{

}

static void decode(const uint8_t *b, uint8_t len)
{
    uint16_t hdr = (uint16_t)(b[0] | (b[1] << 8));
    uint8_t  ndo = (hdr >> 12) & 0x7;
    uint8_t  type = hdr & 0x1F;
    char out[96], *p;

    st.rx_msgs++;

    if (ndo == 0) {
        /* Control message. */
        pd_last_ctrl = type;    /* for the active-sink FSM to wait on */
        if (type == DEF_TYPE_PS_RDY) { p = out; p = s(p, "PD ctrl PS_RDY\r\n"); *p = 0; emit(out); }
        else if (type == DEF_TYPE_ACCEPT) { emit("PD ctrl Accept\r\n"); }
        else if (type == DEF_TYPE_REJECT) { emit("PD ctrl Reject\r\n"); }
        else if (type == DEF_TYPE_GOODCRC) { /* too chatty to stream */ }
        else {
            p = out; p = s(p, "PD ctrl type "); p = u(p, type); p = s(p, "\r\n"); *p = 0;
            emit(out);
        }
        return;
    }

    /* Data message: ndo 32-bit objects at b[2..]. */
    if ((uint16_t)(2 + ndo * 4) > len)
        return;                                 /* truncated capture */

    if (type == DEF_TYPE_SRC_CAP) {
        caps_seq++;    /* marks a FRESH advert, see pd_wait_fresh_caps() */
        st.pdo_count = (ndo > PD_MAX_PDO) ? PD_MAX_PDO : ndo;
        for (uint8_t i = 0; i < st.pdo_count; i++) {
            uint32_t pdo = (uint32_t)b[2 + i * 4] | ((uint32_t)b[3 + i * 4] << 8) |
                           ((uint32_t)b[4 + i * 4] << 16) | ((uint32_t)b[5 + i * 4] << 24);
            decode_pdo(pdo, &st.pdo[i]);
        }
        if (pd_stream) {
            for (uint8_t i = 0; i < st.pdo_count; i++) {
                p = out; p = s(p, "PD PDO "); p = u(p, i + 1); p = s(p, ": ");
                if (st.pdo[i].kind == 0) {
                    p = mv(p, st.pdo[i].v_mv); p = s(p, "V ");
                    p = u(p, st.pdo[i].i_ma); p = s(p, "mA fixed\r\n");
                } else if (st.pdo[i].kind == 3) {
                    p = s(p, "PPS "); p = mv(p, st.pdo[i].v_min_mv); p = s(p, "-");
                    p = mv(p, st.pdo[i].v_mv); p = s(p, "V ");
                    p = u(p, st.pdo[i].i_ma); p = s(p, "mA\r\n");
                } else {
                    p = s(p, "batt/var\r\n");
                }
                *p = 0; emit(out);
            }
        }
        return;
    }

    if (type == DEF_TYPE_REQUEST) {
        uint32_t rdo = (uint32_t)b[2] | ((uint32_t)b[3] << 8) |
                       ((uint32_t)b[4] << 16) | ((uint32_t)b[5] << 24);
        uint8_t pos = (rdo >> 28) & 0x7;
        st.have_contract = true;
        st.contract_pos = pos;

        bool pps = (pos >= 1 && pos <= st.pdo_count && st.pdo[pos - 1].kind == 3);
        if (pps) {
            st.contract_v_mv = ((rdo >> 9) & 0x7FF) * 20u;   /* 20 mV units */
            st.contract_i_ma = (rdo & 0x7F) * 50u;           /* 50 mA units */
        } else {
            st.contract_v_mv = (pos >= 1 && pos <= st.pdo_count) ? st.pdo[pos - 1].v_mv : 0;
            st.contract_i_ma = ((rdo >> 10) & 0x3FF) * 10u;  /* operating current */
        }
        if (pd_stream) {
            p = out; p = s(p, "PD Request PDO"); p = u(p, pos); p = s(p, " ");
            p = mv(p, st.contract_v_mv); p = s(p, "V ");
            p = u(p, st.contract_i_ma); p = s(p, "mA\r\n"); *p = 0;
            emit(out);
        }
        return;
    }
    /* Other data messages (SNK_CAP, VDM, ...) ignored for now. */
}

void pd_poll(void)
{
    while (cap_tail != cap_head) {
        uint8_t idx = cap_tail;
        uint8_t len = cap_len[idx];
        uint8_t local[PD_SLOT_LEN];
        for (uint8_t i = 0; i < len; i++)
            local[i] = cap_buf[idx][i];
        cap_tail = (uint8_t)((cap_tail + 1) % PD_SLOTS);

        decode(local, len);
        last_rx_ms = millis();
        st.cc = (cc_sel == 0) ? "CC1" : "CC2";
    }

    /*
     * Orientation search: if the current line has been silent for a while and
     * we have never locked, try the other one. Once packets arrive,
     * last_rx_ms keeps advancing and this never fires.
     *
     * This used to stand down for all of active mode, which made `pd sink`
     * deaf on a fresh boot: it locks line 0 without ever flipping, so a cable
     * seated the other way round (USB-C is reversible, so that is a coin
     * toss) left the sniffer on the silent line reporting 0 msgs forever.
     * Only a request in progress may own the line. Since Rd now hangs off
     * PA0 rather than the PHY, flipping the RX line no longer disturbs the
     * termination we are presenting.
     */
    if (!pd_in_request && st.rx_msgs == 0 && (millis() - last_rx_ms) > 300) {
        pd_select_cc((uint8_t)(cc_sel ^ 1));
        last_rx_ms = millis();
    }
}

void pd_set_stream(bool on) { pd_stream = on; }
const pd_state_t *pd_get_state(void) { return &st; }

/* ---- active sink (pd req) ---- */

/* Present Rd on BOTH lines (Type-C sink detection) but RX/TX on `line`. */
static void pd_active_select(uint8_t line)
{
    USBPD->PORT_CC1 = CC_CMP_66;
    USBPD->PORT_CC2 = CC_CMP_66;
    /* One pin drives the NMOS of both CC lines, which is exactly the
     * "Rd on both" this function wants. */
    cc_rd_set(true);
    if (line)
        USBPD->CONFIG |= CC_SEL;
    else
        USBPD->CONFIG &= (uint16_t)~CC_SEL;
    cc_sel = line;
    pd_arm_rx();
}

/* Pump the decoder while waiting, up to `ms`. Returns true if `want_pdos` and
 * a PDO list arrived, or (want_pdos == false) if a control message of
 * `ctrl` type arrived. */
/*
 * Wait for a Source_Capabilities to ARRIVE, rather than for a list to exist.
 * The distinction is the whole ballgame: the spec gives a sink tSenderResponse
 * (24-30 ms) to answer an advert, so a Request fired at an arbitrary moment is
 * simply ignored and the attempt dies as "Request sent, no Accept".
 */
static bool pd_wait_fresh_caps(uint32_t ms)
{
    uint32_t seq0 = caps_seq;
    uint32_t t0 = millis();

    while (millis() - t0 < ms) {
        pd_poll();
        if (caps_seq != seq0)
            return true;
    }
    return false;
}

static bool pd_wait(uint32_t ms, bool want_pdos, uint8_t ctrl)
{
    uint32_t t0 = millis();
    while (millis() - t0 < ms) {
        pd_poll();
        if (want_pdos && st.pdo_count > 0)
            return true;
        if (!want_pdos && pd_last_ctrl == ctrl)
            return true;
    }
    return false;
}

/* Returns a short status string; the command prints it. */
/* Send a control message (header only, no data objects). */
static void pd_send_ctrl(uint8_t type)
{
    uint8_t hdr[2];

    hdr[0] = (uint8_t)(type | 0x40);               /* PD2.0, sink/UFP */
    hdr[1] = (uint8_t)((pd_tx_id & 0x7) << 1);     /* 0 data objects */

    pd_last_ctrl = 0xFF;
    NVIC_DisableIRQ(USBPD_IRQn);
    pd_tx_blocking(hdr, 2);
    NVIC_EnableIRQ(USBPD_IRQn);
    pd_tx_id++;
}

/*
 * Get a Source_Capabilities advert onto the wire, by waiting for one and then,
 * if the source stays quiet, asking for it.
 *
 * Waiting alone is enough only while nobody has answered the source, because
 * it re-advertises about once a second. The moment a contract stands it goes
 * quiet for good, so every later `pd req` would fail - which is exactly what
 * happened after the first successful negotiation. Get_Source_Cap is the
 * sink's way to ask, and its answer puts us back inside tSenderResponse.
 */
static bool pd_solicit_caps(uint32_t wait_ms, uint32_t answer_ms)
{
    if (pd_wait_fresh_caps(wait_ms))
        return true;
    pd_send_ctrl(DEF_TYPE_GET_SRC_CAP);
    if (pd_wait_fresh_caps(answer_ms))
        return true;

    /*
     * Still nothing. If our MessageID has drifted out of step the source
     * silently ignores everything we send, and no amount of asking helps.
     * Soft_Reset is the spec's recovery: both counters go back to zero and
     * the source answers Accept and then re-sends its capabilities. It is
     * sent with MessageID 0 by definition.
     */
    pd_tx_id = 0;
    pd_send_ctrl(DEF_TYPE_SOFT_RESET);
    return pd_wait_fresh_caps(answer_ms);
}

static const char *pd_request_body(uint8_t idx)
{
    if (idx < 1 || idx > PD_MAX_PDO)
        return "bad PDO index";

    pd_active = true;
    /*
     * Do NOT reset pd_tx_id here. MessageID is per connection, not per
     * command: the spec resets it on Soft_Reset, Hard Reset or a new attach,
     * and nowhere else. Restarting at 0 for every pd req made the source read
     * our message as a retransmission of one it had already handled, so it
     * GoodCRC'd it and did nothing - which looked like Get_Source_Cap going
     * unanswered while the message count climbed.
     *
     * KEEP any PDO list already captured. Source_Capabilities is broadcast
     * only across an attach and cannot be asked for again, so clearing it
     * here cost the caller every request after the first: the moment we
     * become the source's sink it stops re-advertising, and the next pd req
     * cleared the list, waited 800 ms for an advert that was never coming,
     * and left even the passive `pd` display blinded.
     */
    pd_active_select(cc_sel == 0xFF ? 0 : cc_sel);
    /*
     * Always synchronise to a fresh advert, even though the PDO list we hold
     * is perfectly good for validating the index. A source with nobody
     * answering re-advertises about once a second, so the wait is generous
     * enough to catch one. Flip the line once if silent - the charger's Rp is
     * on whichever CC the cable used.
     */
    bool got = pd_solicit_caps(1200, 400);
    if (!got && st.rx_msgs == 0) {
        /* Never heard anything here, so the cable may be the other way round.
         * Once a line is locked, flipping only transmits into the dark and
         * burns half the budget doing it. */
        pd_active_select((uint8_t)(cc_sel ^ 1));
        got = pd_solicit_caps(1200, 400);
    }
    if (!got) {
        pd_active = false;
        pd_select_cc(0);
        return "no advert: Get_Source_Cap and Soft_Reset both unanswered";
    }

    if (idx > st.pdo_count)
        { pd_active = false; return "PDO index above advertised count"; }
    if (st.pdo[idx - 1].kind != 0)
        { pd_active = false; return "only fixed PDOs supported by pd req"; }

    /* Build the Request. RDO for a fixed PDO: operating = max = advertised. */
    uint32_t i10 = st.pdo[idx - 1].i_ma / 10;
    uint32_t rdo = ((uint32_t)(idx & 0x7) << 28) | (1u << 24) |
                   ((i10 & 0x3FF) << 10) | (i10 & 0x3FF);

    pd_tx_buf[0] = (uint8_t)(DEF_TYPE_REQUEST | 0x40);        /* PD2.0, sink/UFP */
    pd_tx_buf[1] = (uint8_t)((1u << 4) | ((pd_tx_id & 0x7) << 1)); /* 1 obj, ID */
    pd_tx_buf[2] = (uint8_t)(rdo & 0xFF);
    pd_tx_buf[3] = (uint8_t)((rdo >> 8) & 0xFF);
    pd_tx_buf[4] = (uint8_t)((rdo >> 16) & 0xFF);
    pd_tx_buf[5] = (uint8_t)((rdo >> 24) & 0xFF);

    pd_last_ctrl = 0xFF;
    NVIC_DisableIRQ(USBPD_IRQn);
    pd_tx_blocking(pd_tx_buf, 6);
    NVIC_EnableIRQ(USBPD_IRQn);
    pd_tx_id++;

    if (!pd_wait(200, false, DEF_TYPE_ACCEPT)) {
        pd_active = false;
        pd_select_cc(cc_sel == 0xFF ? 0 : cc_sel);
        return "Request sent, no Accept";
    }
    
    if (!pd_wait(500, false, DEF_TYPE_PS_RDY)) {
        pd_active = false;
        pd_select_cc(cc_sel == 0xFF ? 0 : cc_sel);
        return "Accepted, waiting for PS_RDY timed out";
    }

    /*
     * Record OUR contract. The decoder fills these fields from a Request seen
     * on the wire, which covers a third party negotiating but never us: we do
     * not receive our own transmission, so a `pd` after a successful `pd req`
     * showed the PDO list and no contract line at all. For a fixed PDO the
     * RDO asks for the advertised maximum as its operating current, so the
     * advertised figures are what stands.
     */
    st.have_contract = true;
    st.contract_pos  = idx;
    st.contract_v_mv = st.pdo[idx - 1].v_mv;
    st.contract_i_ma = st.pdo[idx - 1].i_ma;

    return "Accept + PS_RDY seen - confirm the rail with `read`";
}

/* Thin wrapper so the in-request flag is raised and cleared in exactly one
 * place; the body has seven return paths. */
const char *pd_request(uint8_t idx)
{
    pd_in_request = true;
    const char *r = pd_request_body(idx);
    pd_in_request = false;
    return r;
}

void pd_stop_active(void)
{
    pd_active = false;
    /*
     * Do NOT drop Rd if a button ignited this board: VBUS exists only because
     * a source sees our sink, so removing it here would be the meter switching
     * itself off in response to a shell command. Going passive is then a
     * request we cannot honour, and staying alive matters more.
     */
    if (!cc_rd_latched_ignition()) {
        cc_rd_set(false);
        st.have_contract = false;   /* Rd gone, so nothing stands any more */
    }
    pd_select_cc(cc_sel == 0xFF ? 0 : cc_sel);
}

/*
 * Present the sink termination and nothing else - the analog half of being a
 * sink, split out from the protocol half on purpose. A Type-C source applies
 * vSafe5V the instant it sees Rd, before any PD packet, so this isolates one
 * question the full pd req cannot: does the peripheral's internal CC_PD act
 * as a real Rd on this board? Run it, then `read` the bus voltage:
 *   ~5 V  -> the internal Rd works; the meter IS a sink, and any pd req
 *            failure is in the PD packet layer, not the termination.
 *   ~0 V  -> nothing pulls CC down; the internal CC_PD is not a usable Rd
 *            here and an active sink needs an external Rd (a board change),
 *            which also means pd req can never work on this hardware.
 * Rd is presented on both CC lines (orientation-agnostic, like any sink).
 */
const char *pd_sink_hold(void)
{
    pd_active = true;              /* so caps, if they come, get GoodCRC'd */
    pd_tx_id = 0;
    /* Presenting Rd is no reason to forget what we already decoded - see the
     * note in pd_request(). */
    pd_active_select(cc_sel == 0xFF ? 0 : cc_sel);
    return "Rd on CC1+CC2; source pulses VBUS ~1/s until a Request";
}