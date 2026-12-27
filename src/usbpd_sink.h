/*
 * pd.h - passive USB Power Delivery sniffer.
 *
 * The CH32X035 has a hardware PD PHY (BMC transceiver) on PC14/PC15 = CC1/CC2.
 * On this board CC passes through between the two USB-C connectors and both
 * lines tap PC14/PC15, so the meter can watch the charger<->sink negotiation
 * WITHOUT taking part: comparator and RX only, no Rd/Rp of our own (which
 * would load the CC line and corrupt what we are trying to observe).
 *
 * What a passive sniffer can and cannot see:
 *   - Source_Capabilities (the PDO list) is broadcast at attach and repeated
 *     only until the sink answers. Seen ONLY if we are listening across the
 *     attach; once a contract stands nobody re-sends it and we cannot ask.
 *   - Request / Accept / PS_RDY (the live contract, and every renegotiation
 *     when a load switches profile) - seen always, they happen on the wire.
 *   - PPS: the sink's periodic Request updates - seen live.
 */
#ifndef _USBPD_SINK_H
#define _USBPD_SINK_H

#include <stdint.h>
#include <stdbool.h>

#define PD_MAX_PDO 7

typedef struct {
    uint8_t  kind;        /* 0 fixed, 1 battery, 2 variable, 3 PPS APDO */
    uint32_t raw;
    uint32_t v_mv;        /* fixed: voltage; PPS: max voltage */
    uint32_t v_min_mv;    /* PPS only */
    uint32_t i_ma;        /* max current */
} pd_pdo_t;

/* Configure PC14/PC15 and the PD PHY for passive receive, and start listening.
 * Safe to call once at boot. */
void pd_init(void);

/* Drain and decode captured packets. Call from the main loop. When streaming
 * is on, emits one CDC event line per decoded message. */
void pd_poll(void);

/* Turn per-message CDC event streaming on or off (the `pd stream` command). */
void pd_set_stream(bool on);

/* Snapshot for the `pd` command. */
typedef struct {
    const char *cc;           /* "CC1", "CC2" or "-" if not locked yet */
    uint8_t     pdo_count;
    pd_pdo_t    pdo[PD_MAX_PDO];
    bool        have_contract;
    uint8_t     contract_pos;     /* 1-based PDO index the sink selected */
    uint32_t    contract_v_mv;    /* for PPS, the requested output voltage */
    uint32_t    contract_i_ma;    /* operating current */
    uint32_t    rx_msgs;          /* total decoded messages */
    uint32_t    rx_errors;        /* dropped/oversized captures */
} pd_state_t;

const pd_state_t *pd_get_state(void);

/* Active sink: present Rd, negotiate the given (1-based) fixed PDO, and hold
 * the contract. ONLY valid when the meter is the sole sink (charger on the
 * measured port, meter powered from the data port, nothing downstream) -
 * doing this on a live third-party session corrupts it. Returns a status
 * string. pd_stop_active() returns to passive tapping. */
const char *pd_request(uint8_t idx);
void        pd_stop_active(void);

/* Present just the sink Rd (CC_PD), no negotiation - to test whether the
 * charger applies VBUS, i.e. whether the internal Rd is real. Same force
 * gating and safe-setup requirement as pd_request. */
const char *pd_sink_hold(void);

void cc_rd_set(bool on);
bool cc_rd_get(void);
bool cc_rd_latched_ignition(void);

void     ticks_init(void);   /* start TIM2 1 ms tick */
uint32_t millis(void);       /* milliseconds since ticks_init() */
uint32_t micros(void);       /* microseconds since ticks_init(), wraps at ~71 min */



#endif 