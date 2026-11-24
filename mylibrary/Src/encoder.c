#include "encoder.h"

typedef struct
{
    uint8_t stable;
    uint8_t candidate;
    uint32_t candidate_since;
} EncoderDebounce_t;

typedef enum
{
    ENCODER_ARMED=0,
    ENCODER_WAIT_A_HIGH
} EncoderDetentState_t;

static EncoderDebounce_t EncoderADebounce;
static EncoderDebounce_t EncoderBDebounce;
static EncoderDebounce_t ButtonDebounce;
static volatile int32_t EncoderCount;
static volatile uint8_t ButtonPressEvent;
static EncoderDetentState_t EncoderDetentState;

static uint32_t Encoder_Lock(void)
{
    uint32_t primask=__get_PRIMASK();
    __disable_irq();
    return primask;
}

static void Encoder_Unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static uint8_t Encoder_ReadA(void)
{
    return HAL_GPIO_ReadPin(Encoder_A_GPIO_Port,Encoder_A_Pin)==GPIO_PIN_SET;
}

static uint8_t Encoder_ReadB(void)
{
    return HAL_GPIO_ReadPin(Encoder_B_GPIO_Port,Encoder_B_Pin)==GPIO_PIN_SET;
}

static void Encoder_DebounceInit(EncoderDebounce_t *debounce,uint8_t raw,uint32_t now)
{
    debounce->stable=raw;
    debounce->candidate=raw;
    debounce->candidate_since=now;
}

static uint8_t Encoder_DebounceUpdate(EncoderDebounce_t *debounce,uint8_t raw,uint32_t now,uint32_t delay_ms)
{
    if(raw==debounce->stable)
    {
        debounce->candidate=raw;
        return 0;
    }
    if(raw!=debounce->candidate)
    {
        debounce->candidate=raw;
        debounce->candidate_since=now;
        return 0;
    }
    if((uint32_t)(now-debounce->candidate_since)<delay_ms)return 0;

    debounce->stable=raw;
    return 1;
}

static void Encoder_UpdateDetent(void)
{
    uint32_t now=HAL_GetTick();
    uint32_t primask=Encoder_Lock();
    uint8_t a_changed;

    a_changed=Encoder_DebounceUpdate(&EncoderADebounce,Encoder_ReadA(),now,ENCODER_DEBOUNCE_MS);
    Encoder_DebounceUpdate(&EncoderBDebounce,Encoder_ReadB(),now,ENCODER_DEBOUNCE_MS);
    if(a_changed)
    {
        if(EncoderADebounce.stable==0&&EncoderDetentState==ENCODER_ARMED){
            EncoderCount+=EncoderBDebounce.stable?1:-1;
            EncoderDetentState=ENCODER_WAIT_A_HIGH;
        }
        else if(EncoderADebounce.stable==1&&EncoderDetentState==ENCODER_WAIT_A_HIGH)
        {
            EncoderDetentState=ENCODER_ARMED;
        }
    }
    Encoder_Unlock(primask);
}

void Encoder_Init(void)
{
    uint32_t now=HAL_GetTick();
    uint32_t primask=Encoder_Lock();
    uint8_t a=Encoder_ReadA();

    Encoder_DebounceInit(&EncoderADebounce,a,now);
    Encoder_DebounceInit(&EncoderBDebounce,Encoder_ReadB(),now);
    Encoder_DebounceInit(&ButtonDebounce,HAL_GPIO_ReadPin(Encoder_SW_GPIO_Port,Encoder_SW_Pin)==GPIO_PIN_RESET,now);
    EncoderDetentState=a?ENCODER_ARMED:ENCODER_WAIT_A_HIGH;
    EncoderCount=0;
    ButtonPressEvent=0;
    Encoder_Unlock(primask);
}

void Encoder_Update(void)
{
    uint32_t now;
    uint32_t primask;
    uint8_t pressed;

    Encoder_UpdateDetent();

    now=HAL_GetTick();
    primask=Encoder_Lock();
    pressed=HAL_GPIO_ReadPin(Encoder_SW_GPIO_Port,Encoder_SW_Pin)==GPIO_PIN_RESET;
    if(Encoder_DebounceUpdate(&ButtonDebounce,pressed,now,ENCODER_BUTTON_DEBOUNCE_MS))
    {
        if(ButtonDebounce.stable)ButtonPressEvent=1;
    }
    Encoder_Unlock(primask);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin==Encoder_A_Pin)Encoder_UpdateDetent();
}

int32_t Encoder_GetCount(void)
{
    uint32_t primask=Encoder_Lock();
    int32_t count=EncoderCount;
    Encoder_Unlock(primask);
    return count;
}

void Encoder_ResetCount(int32_t count)
{
    uint32_t primask=Encoder_Lock();
    EncoderCount=count;
    Encoder_Unlock(primask);
}

uint8_t Encoder_GetButtonState(void)
{
    uint32_t primask=Encoder_Lock();
    uint8_t state=ButtonDebounce.stable;
    Encoder_Unlock(primask);
    return state;
}

uint8_t Encoder_GetButtonEvent(void)
{
    uint32_t primask=Encoder_Lock();
    uint8_t event=ButtonPressEvent;
    ButtonPressEvent=0;
    Encoder_Unlock(primask);
    return event;
}
