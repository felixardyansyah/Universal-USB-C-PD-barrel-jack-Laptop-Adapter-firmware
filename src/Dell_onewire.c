#include "Dell_onewire.h"
#include "ch32x035.h"
#include "string.h"
#include <stdbool.h>
#include <stdio.h>

// Dell Charger Payloads — 40-char strings (must be exactly 40 chars)
__attribute__((aligned(4))) const uint8_t dell_45w[] =
    "DELL00AC045195033CN0JNKWD7243853P967DA02";  // 40 chars
__attribute__((aligned(4))) const uint8_t dell_65w[] =
    "DELL00AC065195033CN0JNKWD7243853P967DA02";  // 40 chars (real 65W)
__attribute__((aligned(4))) const uint8_t dell_90w[] =
    "DELL00AC090195033CN0JNKWD7243853P967DA02";  // 40 chars

// Compile-time length checks
_Static_assert(sizeof(dell_45w) - 1 == 40, "dell_45w must be 40 chars");
_Static_assert(sizeof(dell_65w) - 1 == 40, "dell_65w must be 40 chars");
_Static_assert(sizeof(dell_90w) - 1 == 40, "dell_90w must be 40 chars");

static const uint8_t *selected_payload = NULL;

#define DELL_1WIRE_PORT   GPIOA
#define DELL_1WIRE_PIN    GPIO_Pin_0
#define TIM2_PERIOD_TICKS 1000u

// PA0 CFGLR field is bits [3:0]:
// - 0x4 = Input floating (CNF=01, MODE=00)
// - 0x3 = Output push-pull 50 MHz (CNF=00, MODE=11)
#define PA0_CFG_MASK      0x0000000Fu
#define PA0_CFG_IN_FLT    0x00000004u
#define PA0_CFG_OUT_PP50  0x00000003u

typedef enum {
    DELL_MODE_DYNAMIC = 0,
    DELL_MODE_STATIC  = 1
} Dell_Payload_Mode_t;

static Dell_Payload_Mode_t payload_mode = DELL_MODE_STATIC;

// Exact 45-byte frame captured on ESP32-C3 (0x00..0x2C)
__attribute__((aligned(4))) static const uint8_t dell_65w_captured[45] = {
    'D','E','L','L','0','0','A','C','0','6','5','1','9','5','0','3','3',
    'C','N','0','J','N','K','W','D','7','2','4','3','8','5','3','P','9','6','7','D','A','0','2',
    0xF7, 0xDA, 'E', '0', '5'
};

// Dynamic frame buffer: 40-char string + 2-byte CRC-16 + 3-byte suffix
__attribute__((aligned(4))) static uint8_t dynamic_frame[45];

void Dell_Set_Payload_Mode(Dell_Payload_Mode_t mode) {
    payload_mode = mode;
}

//-----------------------------------------------------------------
// EXTI0 falling-edge detection for 1-Wire read slots
//-----------------------------------------------------------------
static volatile uint8_t ow_fall_flag = 0;

void EXTI7_0_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void EXTI7_0_IRQHandler(void) {
    if (EXTI_GetITStatus(EXTI_Line0) != RESET) {
        ow_fall_flag = 1;
        EXTI_ClearITPendingBit(EXTI_Line0);
    }
}

//-----------------------------------------------------------------
// Dallas CRC-8 & CRC-16/ARC
//-----------------------------------------------------------------
static const uint8_t ow_crc8_table[256] = {
    0x00,0x5E,0xBC,0xE2,0x61,0x3F,0xDD,0x83,0xC2,0x9C,0x7E,0x20,0xA3,0xFD,0x1F,0x41,
    0x9D,0xC3,0x21,0x7F,0xFC,0xA2,0x40,0x1E,0x5F,0x01,0xE3,0xBD,0x3E,0x60,0x82,0xDC,
    0x23,0x7D,0x9F,0xC1,0x42,0x1C,0xFE,0xA0,0xE1,0xBF,0x5D,0x03,0x80,0xDE,0x3C,0x62,
    0xBE,0xE0,0x02,0x5C,0xDF,0x81,0x63,0x3D,0x7C,0x22,0xC0,0x9E,0x1D,0x43,0xA1,0xFF,
    0x46,0x18,0xFA,0xA4,0x27,0x79,0x9B,0xC5,0x84,0xDA,0x38,0x66,0xE5,0xBB,0x59,0x07,
    0xDB,0x85,0x67,0x39,0xBA,0xE4,0x06,0x58,0x19,0x47,0xA5,0xFB,0x78,0x26,0xC4,0x9A,
    0x65,0x3B,0xD9,0x87,0x04,0x5A,0xB8,0xE6,0xA7,0xF9,0x1B,0x45,0xC6,0x98,0x7A,0x24,
    0xF8,0xA6,0x44,0x1A,0x99,0xC7,0x25,0x7B,0x3A,0x64,0x86,0xD8,0x5B,0x05,0xE7,0xB9,
    0x8C,0xD2,0x30,0x6E,0xED,0xB3,0x51,0x0F,0x4E,0x10,0xF2,0xAC,0x2F,0x71,0x93,0xCD,
    0x11,0x4F,0xAD,0xF3,0x70,0x2E,0xCC,0x92,0xD3,0x8D,0x6F,0x31,0xB2,0xEC,0x0E,0x50,
    0xAF,0xF1,0x13,0x4D,0xCE,0x90,0x72,0x2C,0x6D,0x33,0xD1,0x8F,0x0C,0x52,0xB0,0xEE,
    0x32,0x6C,0x8E,0xD0,0x53,0x0D,0xEF,0xB1,0xF0,0xAE,0x4C,0x12,0x91,0xCF,0x2D,0x73,
    0xCA,0x94,0x76,0x28,0xAB,0xF5,0x17,0x49,0x08,0x56,0xB4,0xEA,0x69,0x37,0xD5,0x8B,
    0x57,0x09,0xEB,0xB5,0x36,0x68,0x8A,0xD4,0x95,0xCB,0x29,0x77,0xF4,0xAA,0x48,0x16,
    0xE9,0xB7,0x55,0x0B,0x88,0xD6,0x34,0x6A,0x2B,0x75,0x97,0xC9,0x4A,0x14,0xF6,0xA8,
    0x74,0x2A,0xC8,0x96,0x15,0x4B,0xA9,0xF7,0xB6,0xE8,0x0A,0x54,0xD7,0x89,0x6B,0x35
};

static const uint16_t ow_crc16_table[256] = {
    0x0000,0xC0C1,0xC181,0x0140,0xC301,0x03C0,0x0280,0xC241,
    0xC601,0x06C0,0x0780,0xC741,0x0500,0xC5C1,0xC481,0x0440,
    0xCC01,0x0CC0,0x0D80,0xCD41,0x0F00,0xCFC1,0xCE81,0x0E40,
    0x0A00,0xCAC1,0xCB81,0x0B40,0xC901,0x09C0,0x0880,0xC841,
    0xD801,0x18C0,0x1980,0xD941,0x1B00,0xDBC1,0xDA81,0x1A40,
    0x1E00,0xDEC1,0xDF81,0x1F40,0xDD01,0x1DC0,0x1C80,0xDC41,
    0x1400,0xD4C1,0xD581,0x1540,0xD701,0x17C0,0x1680,0xD641,
    0xD201,0x12C0,0x1380,0xD341,0x1100,0xD1C1,0xD081,0x1040,
    0xF001,0x30C0,0x3180,0xF141,0x3300,0xF3C1,0xF281,0x3240,
    0x3600,0xF6C1,0xF781,0x3740,0xF501,0x35C0,0x3480,0xF441,
    0x3C00,0xFCC1,0xFD81,0x3D40,0xFF01,0x3FC0,0x3E80,0xFE41,
    0xFA01,0x3AC0,0x3B80,0xFB41,0x3900,0xF9C1,0xF881,0x3840,
    0x2800,0xE8C1,0xE981,0x2940,0xEB01,0x2BC0,0x2A80,0xEA41,
    0xEE01,0x2EC0,0x2F80,0xEF41,0x2D00,0xEDC1,0xEC81,0x2C40,
    0xE401,0x24C0,0x2580,0xE541,0x2700,0xE7C1,0xE681,0x2640,
    0x2200,0xE2C1,0xE381,0x2340,0xE101,0x21C0,0x2080,0xE041,
    0xA001,0x60C0,0x6180,0xA141,0x6300,0xA3C1,0xA281,0x6240,
    0x6600,0xA6C1,0xA781,0x6740,0xA501,0x65C0,0x6480,0xA441,
    0x6C00,0xACC1,0xAD81,0x6D40,0xAF01,0x6FC0,0x6E80,0xAE41,
    0xAA01,0x6AC0,0x6B80,0xAB41,0x6900,0xA9C1,0xA881,0x6840,
    0x7800,0xB8C1,0xB981,0x7940,0xBB01,0x7BC0,0x7A80,0xBA41,
    0xBE01,0x7EC0,0x7F80,0xBF41,0x7D00,0xBDC1,0xBC81,0x7C40,
    0xB401,0x74C0,0x7580,0xB541,0x7700,0xB7C1,0xB681,0x7640,
    0x7200,0xB2C1,0xB381,0x7340,0xB101,0x71C0,0x7080,0xB041,
    0x5000,0x90C1,0x9181,0x5140,0x9301,0x53C0,0x5280,0x9241,
    0x9601,0x56C0,0x5780,0x9741,0x5500,0x95C1,0x9481,0x5440,
    0x9C01,0x5CC0,0x5D80,0x9D41,0x5F00,0x9FC1,0x9E81,0x5E40,
    0x5A00,0x9AC1,0x9B81,0x5B40,0x9901,0x59C0,0x5880,0x9841,
    0x8801,0x48C0,0x4980,0x8941,0x4B00,0x8BC1,0x8A81,0x4A40,
    0x4E00,0x8EC1,0x8F81,0x4F40,0x8D01,0x4DC0,0x4C80,0x8C41,
    0x4400,0x84C1,0x8581,0x4540,0x8701,0x47C0,0x4680,0x8641,
    0x8201,0x42C0,0x4380,0x8341,0x4100,0x81C1,0x8081,0x4040
};

static uint8_t ow_crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        crc = ow_crc8_table[crc ^ data[i]];
    }
    return crc;
}

static uint16_t ow_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0x0000;
    for (size_t i = 0; i < len; i++) {
        crc = (uint16_t)((crc >> 8) ^ ow_crc16_table[(crc ^ data[i]) & 0xFFu]);
    }
    return crc;
}

//-----------------------------------------------------------------
// Wrap-Safe TIM2 Microsecond Helpers (1 MHz tick, 0..999 period)
//-----------------------------------------------------------------
static inline uint16_t tim2_elapsed_us(uint16_t start) {
    uint16_t now = (uint16_t)TIM2->CNT;
    if (now >= start) {
        return (uint16_t)(now - start);
    }
    return (uint16_t)(now + TIM2_PERIOD_TICKS - start);
}

static void ow_delay_us(uint16_t us) {
    uint16_t start = (uint16_t)TIM2->CNT;
    while (tim2_elapsed_us(start) < us) { }
}

//-----------------------------------------------------------------
// Fast Register GPIO Helpers on PA0
//-----------------------------------------------------------------
static inline void ow_pin_low(void) {
    GPIOA->BCR = DELL_1WIRE_PIN;
    GPIOA->CFGLR = (GPIOA->CFGLR & ~PA0_CFG_MASK) | PA0_CFG_OUT_PP50;
}

static inline void ow_release(void) {
    GPIOA->CFGLR = (GPIOA->CFGLR & ~PA0_CFG_MASK) | PA0_CFG_IN_FLT;
}

static inline uint8_t ow_pin_read(void) {
    return (GPIOA->INDR & DELL_1WIRE_PIN) ? 1u : 0u;
}

//-----------------------------------------------------------------
// 1-Wire Protocol Helpers (EXTI-based falling edge detection)
//-----------------------------------------------------------------
static void ow_send_bit(uint8_t bit) {
    ow_fall_flag = 0;
    ow_release();

    uint16_t wait_start = (uint16_t)TIM2->CNT;
    while (!ow_fall_flag && tim2_elapsed_us(wait_start) < 2000) { }
    if (!ow_fall_flag) {
        ow_release();
        return;
    }

    uint16_t slot_start = (uint16_t)TIM2->CNT;

    if (bit == 0) {
        ow_pin_low();
        ow_delay_us(15);
        ow_release();
    } else {
        ow_release();
    }

    while (!ow_pin_read() && tim2_elapsed_us(slot_start) < 25) { }
}

static void ow_send_byte(uint8_t byte) {
    for (uint8_t i = 0; i < 8; i++) {
        ow_send_bit(byte & 0x01u);
        byte >>= 1;
    }
}

static uint8_t ow_read_bit(void) {
    ow_fall_flag = 0;
    ow_release();

    uint16_t wait_start = (uint16_t)TIM2->CNT;
    while (!ow_fall_flag && tim2_elapsed_us(wait_start) < 2000) { }
    if (!ow_fall_flag) return 1;

    uint16_t fall_t = (uint16_t)TIM2->CNT;

    while (tim2_elapsed_us(fall_t) < 18) { }
    uint8_t bit = ow_pin_read() ? 1u : 0u;

    while (!ow_pin_read() && tim2_elapsed_us(fall_t) < 80) { }

    return bit;
}

static uint8_t ow_wait_for_reset(void) {
    ow_release();

    uint16_t prev_tick = (uint16_t)TIM2->CNT;
    uint16_t tick_count = 0;
    while (ow_pin_read()) {
        uint16_t now = (uint16_t)TIM2->CNT;
        if (now != prev_tick) {
            prev_tick = now;
            if (++tick_count >= 20000) return 0;
        }
    }

    uint16_t low_start = (uint16_t)TIM2->CNT;
    uint16_t low_duration = 0;
    while (!ow_pin_read()) {
        low_duration = tim2_elapsed_us(low_start);
        if (low_duration >= 950) break;
    }

    if (low_duration < 400) {
        return 0;
    }

    return 1;
}

static void ow_send_presence(void) {
    ow_delay_us(15);
    ow_pin_low();
    ow_delay_us(160);
    ow_release();
}

//-----------------------------------------------------------------
// Public Functions
//-----------------------------------------------------------------
void Dell_PIOC_Init(void) {
    printf("\r\n[Dell] 1-Wire Init Starting (PA0 / TIM2)...\r\n");

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    ow_release();

    // Configure EXTI0 on PA0 falling edge
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    EXTI_InitTypeDef exti;
    exti.EXTI_Line = EXTI_Line0;
    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Falling;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&exti);

    NVIC_InitTypeDef nvic;
    nvic.NVIC_IRQChannel = EXTI7_0_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    selected_payload = dell_65w;

    uint16_t test_crc = ow_crc16(dell_65w, 40);
    printf("[Dell] CRC16(dell_65w,40)=%04X (expect DAF7) %s\r\n",
           test_crc, (test_crc == 0xDAF7) ? "[OK]" : "[BAD]");

    printf("[Dell] Init Complete\r\n");
}

void Send_Dell_Charger_Profile(int wattage, bool powerenable) {
    if (wattage > 0 && powerenable) {
        if (wattage >= 40 && wattage <= 50) {
            selected_payload = dell_45w;
        } else if (wattage > 50 && wattage <= 66) {
            selected_payload = dell_65w;
        } else if (wattage > 66) {
            selected_payload = dell_90w;
        } else {
            selected_payload = dell_65w;
        }
    }
}

void Dell_1Wire_Process(void) {
    if (!ow_wait_for_reset()) return;

    ow_send_presence();

    uint8_t rx_buf[4] = {0};
    uint8_t rx_count = 0;

    bool tx_done = false;
    const char *tx_mode_str = "NONE";
    uint8_t tx_cmd_crc = 0;
    size_t tx_len = 0;
    uint16_t tx_crc16 = 0;
    const uint8_t *tx_preview = NULL;

    while (rx_count < 4) {
        // Fast idle check (3 ms) before committing to a byte
        {
            uint16_t last_t = (uint16_t)TIM2->CNT;
            uint16_t wait_us = 0;
            ow_release();
            while (ow_pin_read()) {
                uint16_t now = (uint16_t)TIM2->CNT;
                if (now != last_t) {
                    wait_us += (now >= last_t) ? (uint16_t)(now - last_t)
                                               : (uint16_t)(now + TIM2_PERIOD_TICKS - last_t);
                    last_t = now;
                    if (wait_us >= 3000) {
                        goto done;
                    }
                }
            }
        }

        uint8_t byte = 0;

        // Bit 0: we already saw the falling edge
        {
            uint16_t fall_t = (uint16_t)TIM2->CNT;
            while (tim2_elapsed_us(fall_t) < 18) { }
            if (ow_pin_read()) byte |= 1u;
            // NO trailing wait — bit 1's ow_read_bit() catches the next edge
        }

        // Bits 1..7 via EXTI-based ow_read_bit()
        for (uint8_t i = 1; i < 8; i++) {
            if (ow_read_bit()) byte |= (1u << i);
        }

        rx_buf[rx_count++] = byte;

        // 0x33 Read ROM — respond immediately after first byte
        if (rx_count == 1 && rx_buf[0] == 0x33) {
            static const uint8_t rom_id[8] = {0x09,0x9E,0x80,0x04,0x26,0x00,0x00,0xEE};
            for (int i = 0; i < 8; i++) ow_send_byte(rom_id[i]);
            ow_release();
            return;   // NO printf — return immediately to catch next reset
        }
    }

    // 0xCC Skip ROM -> 0xF0 Read Memory + addr
    if (rx_count == 4 && rx_buf[1] == 0xF0 && selected_payload != NULL) {
        uint8_t cmd_hdr[3] = { rx_buf[1], rx_buf[2], rx_buf[3] };
        uint8_t cmd_crc = ow_crc8(cmd_hdr, 3);

        const uint8_t *tx_buf = NULL;
        size_t tx_len_bytes = 0;
        uint16_t data_crc = 0;

        if (payload_mode == DELL_MODE_STATIC) {
            tx_buf = dell_65w_captured;
            tx_len_bytes = sizeof(dell_65w_captured);
            tx_mode_str = "STATIC";
            data_crc = (uint16_t)tx_buf[40] | ((uint16_t)tx_buf[41] << 8);
        } else {
            memcpy(dynamic_frame, selected_payload, 40);
            data_crc = ow_crc16(selected_payload, 40);
            dynamic_frame[40] = (uint8_t)(data_crc & 0xFFu);
            dynamic_frame[41] = (uint8_t)((data_crc >> 8) & 0xFFu);
            dynamic_frame[42] = 'E';
            dynamic_frame[43] = '0';
            dynamic_frame[44] = '5';

            tx_buf = dynamic_frame;
            tx_len_bytes = 45;
            tx_mode_str = "DYNAMIC";
        }

        ow_send_byte(cmd_crc);
        for (size_t i = 0; i < tx_len_bytes; i++) {
            ow_send_byte(tx_buf[i]);
        }
        ow_release();

        tx_done = true;
        tx_cmd_crc = cmd_crc;
        tx_len = tx_len_bytes;
        tx_crc16 = data_crc;
        tx_preview = tx_buf;
    }

done:
    // NO printf here — return immediately to catch next reset
    (void)tx_done;
    (void)tx_preview;
    (void)tx_mode_str;
    (void)tx_cmd_crc;
    (void)tx_len;
    (void)tx_crc16;
    (void)rx_buf;
    (void)rx_count;
}

uint8_t Dell_Get_OW_State(void) {
    return (uint8_t)0;
}