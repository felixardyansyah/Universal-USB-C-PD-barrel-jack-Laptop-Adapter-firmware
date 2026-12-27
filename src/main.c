#include <stdio.h>
#include <ch32x035.h>
#include <debug.h>
#include "Dell_onewire.h"
#include <string.h>
#include <usbpd_def.h>
#include <usbpd_sink.h>

// --- GPIO DEFINITIONS ---
#define LED1_PIN GPIO_Pin_7
#define LED2_PIN GPIO_Pin_6
#define LED3_PIN GPIO_Pin_5
#define PORT_CLOCK_ENABLE RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC, ENABLE)

#define HP1 GPIO_Pin_3
#define HP2 GPIO_Pin_2
#define HP3 GPIO_Pin_1

// --- INTERRUPT HANDLER DECLARATIONS ---
void NMI_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void HardFault_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM1_UP_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

// --- GLOBAL VARIABLES ---
volatile UINT8 Tim_Ms_Cnt = 0;
UINT32 Led_Timer = 0;
UINT8 Tmr_Ms_Dlt = 0;
UINT8 Tmr_Ms_Cnt_Last = 0;

// --- FUNCTION PROTOTYPES ---
void TIM1_Init(u16 arr, u16 psc);
void GPIOOUTPUT_SETINIT(void);

// --- TIMER INITIALIZATION ---
void TIM1_Init(u16 arr, u16 psc) {
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure = {0};
    NVIC_InitTypeDef NVIC_InitStructure = {0};
    
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
    
    TIM_TimeBaseInitStructure.TIM_Period = arr;
    TIM_TimeBaseInitStructure.TIM_Prescaler = psc;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);
    
    TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    
    NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    
    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);
    TIM_Cmd(TIM1, ENABLE);
}

// --- GPIO INITIALIZATION ---
void LED_SETINIT(void) {
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    
    // Configure all three LEDs
    GPIO_InitStructure.GPIO_Pin = LED1_PIN | LED2_PIN | LED3_PIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    
    // Start with all LEDs off
    GPIO_WriteBit(GPIOA, LED1_PIN, Bit_RESET);
    GPIO_WriteBit(GPIOA, LED2_PIN, Bit_RESET);
    GPIO_WriteBit(GPIOA, LED3_PIN, Bit_RESET);
}

// LED1 = GREEN
// LED2 = WHITE
// LED3 = ORANGE
static void LED_Orange_Blink(uint32_t now) {
    static uint32_t last_ms = 0;
    static bool state = false;

    GPIO_WriteBit(GPIOA, LED1_PIN | LED2_PIN, Bit_RESET);
    if ((now - last_ms) >= 500) {
        last_ms = now;
        state = !state;
        GPIO_WriteBit(GPIOA, LED3_PIN, state ? Bit_SET : Bit_RESET);
    }
}

void LED_STATUS_PLAY(int ChargerWatt) {
    if (ChargerWatt <= 0) {
        GPIO_WriteBit(GPIOA, LED1_PIN | LED2_PIN | LED3_PIN, Bit_RESET);
        return;
    }
    if (ChargerWatt <= 45) {
        GPIO_WriteBit(GPIOA, LED3_PIN | LED1_PIN, Bit_RESET);
        GPIO_WriteBit(GPIOA, LED2_PIN, Bit_SET);
    } else if (ChargerWatt <= 66) {
        GPIO_WriteBit(GPIOA, LED2_PIN | LED3_PIN, Bit_RESET);
        GPIO_WriteBit(GPIOA, LED1_PIN, Bit_SET);
    } else {
        GPIO_WriteBit(GPIOA, LED1_PIN | LED2_PIN, Bit_RESET);
        GPIO_WriteBit(GPIOA, LED3_PIN, Bit_SET);
    }
}


// --- GPIO INITIALIZATION ---
void MOSFET_POWER_SETINIT(void) {
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    
    // Configure power Main P-MOSFET
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    // Start with P-MOSFET off
    GPIO_WriteBit(GPIOA, GPIO_Pin_4, Bit_RESET);
}

// --- GPIO INITIALIZATION ---
void HP_Smartpin_watt_select_SETINIT(void) {
    GPIO_InitTypeDef GPIO_InitStructure1 = {0};
    GPIO_InitStructure1.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure1.GPIO_Speed = GPIO_Speed_50MHz;

    // Configure HP select P-MOSFET
    GPIO_InitStructure1.GPIO_Pin = HP1 | HP2 | HP3;
    GPIO_Init(GPIOA, &GPIO_InitStructure1);
    
    // Start with all  HP select P-MOSFET off
    GPIO_WriteBit(GPIOA, HP1, Bit_RESET);
    GPIO_WriteBit(GPIOA, HP2, Bit_RESET);
    GPIO_WriteBit(GPIOA, HP3, Bit_RESET);
}

void HP_Smartpin_watt_select(int ChargerWatt, bool powerenable) {
    if(ChargerWatt >= 0) {  // Only show if valid power
        if(ChargerWatt > 40 && ChargerWatt <= 50 && powerenable == 1) {
            // 0-45W: LED1 on (Green)
            GPIO_WriteBit(GPIOA, HP1, Bit_SET);
            GPIO_WriteBit(GPIOA, HP2, Bit_RESET);
            GPIO_WriteBit(GPIOA, HP3, Bit_RESET);
            // printf("HP power on on 45W");
        }
        else if(ChargerWatt > 50 && ChargerWatt <= 66 && powerenable == 1) {
            // 50-66W: LED2 on (Yellow)
            GPIO_WriteBit(GPIOA, HP2, Bit_SET);
            GPIO_WriteBit(GPIOA, HP3, Bit_RESET);
            GPIO_WriteBit(GPIOA, HP1, Bit_RESET);
            // printf("HP power on on 65W");
        }
        else if(ChargerWatt <= 66 && powerenable == 1 ){ // > 66W
            // 67W+: LED3 on (Red)
            GPIO_WriteBit(GPIOA, HP3, Bit_SET);
            GPIO_WriteBit(GPIOA, HP2, Bit_RESET);
            GPIO_WriteBit(GPIOA, HP1, Bit_RESET);
            // printf("HP power on on 90W");
        }
    }
}


int watt = 0;
bool mosfet_enable = 0;

// --- MAIN FUNCTION ---
int main(void) {
    PORT_CLOCK_ENABLE;
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);
    SystemCoreClockUpdate();
    Delay_Init();
    Delay_Ms(1000);
    ticks_init();
    USART_Printf_Init(115200);


    // One-shot boot check (only if those fields exist in your usbpd_sink.h)
    const pd_state_t *st_boot = pd_get_state();
    const char *cc_str = (st_boot->cc != NULL && st_boot->cc[0] != '\0')
        ? st_boot->cc
        : "NONE";


    printf("SYSTEM RUNNING\r\n");
    printf("========================================\r\n");
    printf("SystemClk: %d Hz\r\n", (int)SystemCoreClock);
    RCC_ClocksTypeDef RCC_Clocks;
    RCC_GetClocksFreq(&RCC_Clocks);
    printf("APB1: %lu Hz\r\n", RCC_Clocks.PCLK1_Frequency);
    printf("ChipID: %08x\r\n", (unsigned)DBGMCU_GetCHIPID());
    printf("TIM2 PSC: %u | ATRLR: %u | CNT: %u\r\n",(unsigned)TIM2->PSC, (unsigned)TIM2->ATRLR, (unsigned)TIM2->CNT);
    printf("PD pdo_count=%u have_contract=%u cc=%s\r\n",
           (unsigned)st_boot->pdo_count,
           (unsigned)st_boot->have_contract,
           cc_str);
    printf("========================================\r\n\r\n");


    LED_SETINIT();
    MOSFET_POWER_SETINIT();
    printf("ENABLING DELL AND HP PROTOCOL\r\n");
    Dell_PIOC_Init();
    HP_Smartpin_watt_select_SETINIT();
    printf("DELL AND HP PROTOCOL ENABLE\r\n");
    MOSFET_POWER_SETINIT();
    
    

    // ---------------------------------------------------------------
    // PD init (passive sniffer — starts receiving, no TX yet)
    // ---------------------------------------------------------------
    pd_init();

    bool negotiation_done = false;
    uint32_t last_reneg_ms = 0;
    uint8_t low_pwr_retries = 0;
    uint8_t last_pdo_count = 0;

    while (1) {
        pd_poll();
        const pd_state_t *st = pd_get_state();
        uint32_t now = millis();

        // Reset retry budget whenever the charger re-advertises PDOs or disconnects
        if (st->pdo_count != last_pdo_count) {
            last_pdo_count = st->pdo_count;
            low_pwr_retries = 0;
        }

        // 1. Disconnect or Contract Drop Detection
        if (st->pdo_count == 0 || (!st->have_contract && negotiation_done)) {
            watt = 0;
            mosfet_enable = 0;
            negotiation_done = false;
            low_pwr_retries = 0;
            GPIO_WriteBit(GPIOA, GPIO_Pin_4, Bit_RESET);
            HP_Smartpin_watt_select(0, false);
            if (st->have_contract) {
                pd_stop_active();
            }
        }

        // 2. Negotiate ONCE when capabilities arrive and we have no contract
        if (st->pdo_count > 0 && !negotiation_done && !st->have_contract) {
            uint8_t target_idx = 0;
            uint32_t target_mv = 0;

            for (uint8_t i = 0; i < st->pdo_count; i++) {
                if (st->pdo[i].kind == 0) {
                    if (st->pdo[i].v_mv > target_mv && st->pdo[i].v_mv <= 20000) {
                        target_mv  = st->pdo[i].v_mv;
                        target_idx = i + 1;
                    }
                }
            }

            if (target_idx > 0) {
                negotiation_done = true;
                last_reneg_ms = now;
                const char *res = pd_request(target_idx);

                if (res != NULL && (strstr(res, "timed out") || strstr(res, "no Accept") || strstr(res, "bad"))) {
                    Delay_Ms(500);
                    negotiation_done = false;
                }
            }
        }

        // 3. Contract Active
        if (st->have_contract) {
            uint32_t power_mw = (st->contract_v_mv * st->contract_i_ma) / 1000;
            watt = (int)(power_mw / 1000);
            bool has_20v = (st->contract_v_mv >= 19000);

            // Capped re-negotiation attempt if < 30W (every 4s, max 2 tries per PDO set)
            if (watt < 30 && low_pwr_retries < 2 && ((now - last_reneg_ms) >= 4000)) {
                last_reneg_ms = now;
                low_pwr_retries++;
                negotiation_done = false;
            }

            GPIO_WriteBit(GPIOA, GPIO_Pin_4, Bit_SET);
            if (mosfet_enable == 0) {
                mosfet_enable = 1;
            } else {
                if (!has_20v || watt < 30) {
                    LED_Orange_Blink(now);
                } else {
                    LED_STATUS_PLAY(watt);
                }
                HP_Smartpin_watt_select(watt, true);
                Send_Dell_Charger_Profile(watt, true);
                Dell_1Wire_Process();
            }
        } else {
            mosfet_enable = 0;
            GPIO_WriteBit(GPIOA, GPIO_Pin_4, Bit_RESET);
            LED_Orange_Blink(now);
        }
    }
}























// int main(void) {
//     PORT_CLOCK_ENABLE;
//     NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);
//     SystemCoreClockUpdate();
//     Delay_Init();
//     SDI_Printf_Enable();
//     USART_Printf_Init(115200);
//     printf("SYSTEM RUNNING\r\n");
//     printf("\r\n========================================\r\n");
//     printf("SYSTEM RUNNING\r\n");
//     printf("SystemClk: %d Hz\r\n", (int)SystemCoreClock);
//     RCC_ClocksTypeDef RCC_Clocks;
//     RCC_GetClocksFreq(&RCC_Clocks);
//     printf("APB1: %d Hz\r\n", RCC_Clocks.PCLK1_Frequency);
//     printf("ChipID: %08x\r\n", (unsigned)DBGMCU_GetCHIPID());
//     printf("========================================\r\n\r\n");
    

//     LED_SETINIT();
//     MOSFET_POWER_SETINIT();
//     printf("ENABLING DELL AND HP PROTOCOL\r\n");
//     Dell_PIOC_Init();
//     HP_Smartpin_watt_select_SETINIT();
//     printf("DELL AND HP PROTOCOL ENABLE\r\n");
//     MOSFET_POWER_SETINIT();
//     // Initialize USB PD
//     pd_init();
    
//     // Flag to track if we've printed capabilities
//     uint8_t capabilities_printed = 0;
//     uint8_t voltage_requested = 0;
//     uint32_t timeout_counter = 0;
//     static uint32_t last_cc_print_time = 0;

//     // BEFORE the main loop — one-time setup
// uint32_t t0 = millis();
// while (pd_get_state()->pdo_count == 0 && (millis() - t0) < 3000) {
//     pd_poll();
//     Delay_Ms(10);
// }

// if (pd_get_state()->pdo_count == 0) {
//     printf("No passive caps after 3s; will try soliciting\r\n");
// } else {
//     printf("Got %u PDOs passively\r\n", pd_get_state()->pdo_count);
// }


//     while (1) {
        
//     //     LED_STATUS_PLAY(watt);
//     //     timeout_counter++;
//     //     // usbpd_sink_print_rx_debug();
        
//     //     // --- PD negotiation handling ---
//     //     if(usbpd_sink_get_ready() && !capabilities_printed) {
//     //         if(pdControl_g.cc_SourcePDONum > 0) {
//     //             capabilities_printed = 1;
                
//     //             // printf("\r\n=== PD NEGOTIATION COMPLETE ===\r\n");
//     //             // usbpd_sink_print_charger_capabilities();
//     //             // usbpd_sink_print_raw_pdos();
//     //             // Only request voltage once
//     //             if(!voltage_requested) {
//     //                 voltage_requested = 1;
//     //                 if(usbpd_sink_set_request_fixed_voltage(REQUEST_20v)) {
//     //                     // printf("✓ Requesting 20v\r\n");
//     //                 } else {
//     //                     // printf("✗ 20V not available, DISABLE THE POWER\r\n");
//     //                 }
//     //             }
//     //             // printf("===================================\r\n\r\n");
//     //         }
//     //     }

//     //     if(voltage_requested == 1){
//     //         // --- Disconnection detection: only reset when actually disconnected ---
//     //         // Check if CC is truly disconnected (state == CC_IDLE)
//     //         if(timeout_counter - last_cc_print_time >= 50) {  // ~10 seconds (adjust as needed)
//     //             last_cc_print_time = timeout_counter;
//     //             uint8_t cc = usbpd_sink_check_cc_connect();
                
//     //             // Get selected PDO info
//     //             uint8_t pdo_num = pdControl_g.cc_SetPDONum;
//     //             uint16_t voltage = 0, current = 0;
//     //             uint32_t power_mW = 0;
//     //             if(pdo_num > 0 && pdo_num <= 5) {
//     //                 voltage = fixedSourceCap[pdo_num - 1].Voltage;   // mV
//     //                 current = fixedSourceCap[pdo_num - 1].Current;   // mA
//     //                 power_mW = ((uint32_t)voltage * current) / 1000; // mW
//     //             }
                
//     //             // printf("CC Status: ");
//     //             switch(cc) {
//     //             //     case USBPD_CCNONE: printf("NONE"); break;
//     //             //     case USBPD_CC1:    printf("CC1 detected"); break;
//     //             //     case USBPD_CC2:    printf("CC2 detected"); break;
//     //             //     default:           printf("Unknown (%d)", cc); break;
//     //             }
//     //             // printf(" | State: %d", pdControl_g.cc_State);
//     //             // printf(" | Ready: %d", usbpd_sink_get_ready());
//     //             // printf(" | PDOs: %d", pdControl_g.cc_SourcePDONum);
//     //             // printf(" | Selected PDO: %d", pdo_num);
                
//     //             // === FIXED FORMATTED PRINTS ===
//     //             if(pdo_num > 0 && pdo_num <= 5) {
//     //                 // printf(" | %d.%01dV", voltage / 1000, (voltage % 1000) / 100);
//     //                 // printf(" | %d.%02dA", current / 1000, (current % 1000) / 10);
//     //                 // printf(" | %d.%01dW", power_mW / 1000, (power_mW % 1000) / 100);
//     //                 watt = power_mW/1000; 
//     //                 // printf(" | %dw",watt);
//     //             } else {
//     //                 // printf(" | No valid PDO");
//     //             }
//     //             // =============================
                
//     //             // printf(" | CC1 Times: %d", pdControl_g.cc1_ConnectTimes);
//     //             // printf(" | CC2 Times: %d\r\n", pdControl_g.cc2_ConnectTimes);
//     //         }
//     //         uint8_t current_state = (pdControl_g.cc_State == 9) ? 1 : 0;

//     //         if (current_state != last_mosfet_state) {
//     //             last_mosfet_state = current_state;
                
//     //             if (current_state) {
//     //                 mosfet_enable = true;
//     //                 GPIO_WriteBit(GPIOA, GPIO_Pin_4, Bit_SET);
//     //                 // printf("Main power ON\r\n");
//     //             } else {
//     //                 mosfet_enable = false;
//     //                 GPIO_WriteBit(GPIOA, GPIO_Pin_4, Bit_RESET);
//     //                 // printf("Main power OFF\r\n");
//     //             }
//     //         }

//     //         if(mosfet_enable){
//     //             Dell_1Wire_Process();  
//     //             Send_Dell_Charger_Profile(watt, mosfet_enable);
//     //             HP_Smartpin_watt_select(watt, mosfet_enable);
//     //         } else{
//     //         }

//     //     }else{
            
//     //     }
//     }
// }

// --- TIMER INTERRUPT HANDLER ---
void TIM1_UP_IRQHandler(void) {
    if (TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET) {
        Tim_Ms_Cnt++;
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    }
}

// --- EXCEPTION HANDLERS ---
void NMI_Handler(void) {
    while (1);
}

void HardFault_Handler(void) {
    while (1);
}