#ifndef Dell_onewire_H_
#define Dell_onewire_H_
#include "ch32x035.h"
#include "debug.h"
#include <string.h>
#include "ch32x035_adc.h"
#include "ch32x035_awu.h"
#include "ch32x035_dbgmcu.h"
#include "ch32x035_dma.h"
#include "ch32x035_exti.h"
#include "ch32x035_flash.h"
#include "ch32x035_gpio.h"
#include "ch32x035_i2c.h"
#include "ch32x035_iwdg.h"
#include "ch32x035_pwr.h"
#include "ch32x035_rcc.h"
#include "ch32x035_spi.h"
#include "ch32x035_tim.h"
#include "ch32x035_usart.h"
#include "ch32x035_wwdg.h"
#include "ch32x035_misc.h"
#include "PIOC_SFR.h"
#include <stdbool.h>    // ← ADD THIS

#ifdef __cplusplus
 extern "C" {
#endif


void Dell_PIOC_Init(void);
void Send_Dell_Charger_Profile(int wattage, bool powerenable);
void Dell_1Wire_Process(void);   // ← Call this in main loop
uint8_t Dell_Get_OW_State(void);

#ifdef __cplusplus
}
#endif

#endif /* Dell_onewire_H_ */
