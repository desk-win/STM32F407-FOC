#include "dwt.h"
#include "stm32f407xx.h"
#include "stm32f4xx_hal.h"




void DWT_Init(void){
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t Get_DWTTime(void){
    return ((DWT->CYCCNT)/168);
}
