#include "motor.h"

#include "board.h"
#include "motor_Cfg.h"
#include "stm32f10x_adc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"

#define MOTOR_ADC_TIMEOUT 100000UL

static volatile uint8_t motor_initialized;
static uint8_t motor_adc_initialized;
static volatile uint16_t motor_pulse_us[MOTOR_COUNT];
static volatile uint16_t motor_target_pulse_us[MOTOR_COUNT];
static volatile uint32_t motor_last_ramp_tick;
static volatile uint8_t motor_armed;
static volatile uint8_t motor_heartbeat_valid;
static volatile uint32_t motor_last_heartbeat_ms;
static volatile uint32_t motor_last_stop_ms;

static uint32_t Motor_Lock(void)
{
    uint32_t irq_state = __get_PRIMASK();

    __disable_irq();
    return irq_state;
}

/* The arm check and writes share a critical section: a STOP IRQ must not
 * be followed by the rest of an interrupted non-STOP update. */
static Motor_Status_t Motor_LockArmed(uint32_t *irq_state)
{
    Motor_Status_t status;
    uint32_t state = Motor_Lock();

    if (motor_initialized == 0U)
    {
        status = MOTOR_ERR_NOT_INITIALIZED;
    }
    else if (motor_armed == 0U)
    {
        status = MOTOR_ERR_DISARMED;
    }
    else
    {
        *irq_state = state;
        return MOTOR_OK;
    }

    __set_PRIMASK(state);
    return status;
}

static void Motor_SafetyTick(uint32_t now_ms)
{
    if (motor_armed == 0U)
    {
        return;
    }
    if ((uint32_t)(now_ms - motor_last_heartbeat_ms) >= MOTOR_LINK_TIMEOUT_MS)
    {
        Motor_Disarm();
        return;
    }
#if (APP_MODE == APP_MODE_FLIGHT)
    /* Flight writes update this stamp only after publishing a motor vector. */
    if ((uint32_t)(now_ms - motor_last_ramp_tick) >= MOTOR_FLIGHT_UPDATE_TIMEOUT_MS)
    {
        Motor_Disarm();
    }
#endif
}

static uint32_t Motor_GetAPB1TimerClock(void)
{
    RCC_ClocksTypeDef clocks;

    RCC_GetClocksFreq(&clocks);
    if (clocks.HCLK_Frequency == clocks.PCLK1_Frequency)
    {
        return clocks.PCLK1_Frequency;
    }

    return clocks.PCLK1_Frequency * 2U;
}

static uint8_t Motor_WaitForCalibration(uint8_t reset_calibration)
{
    uint32_t timeout = MOTOR_ADC_TIMEOUT;

    if (reset_calibration != 0U)
    {
        while ((ADC_GetResetCalibrationStatus(ADC1) == SET) &&
               (timeout > 0U))
        {
            timeout--;
        }
        return (uint8_t)(ADC_GetResetCalibrationStatus(ADC1) == RESET);
    }

    while ((ADC_GetCalibrationStatus(ADC1) == SET) && (timeout > 0U))
    {
        timeout--;
    }
    return (uint8_t)(ADC_GetCalibrationStatus(ADC1) == RESET);
}

static void Motor_SetCompare(Motor_Channel_t channel, uint16_t pulse_us)
{
    switch (channel)
    {
        case MOTOR_CH1:
            TIM_SetCompare1(TIM2, pulse_us);
            break;
        case MOTOR_CH2:
            TIM_SetCompare2(TIM2, pulse_us);
            break;
        case MOTOR_CH3:
            TIM_SetCompare3(TIM2, pulse_us);
            break;
        case MOTOR_CH4:
            TIM_SetCompare4(TIM2, pulse_us);
            break;
        default:
            break;
    }
}

static uint16_t Motor_ApproachPulse(uint16_t current,
                                   uint16_t target,
                                   uint16_t step)
{
    uint16_t distance;

    if (current == target)
    {
        return current;
    }

    distance = (current < target) ?
        (uint16_t)(target - current) : (uint16_t)(current - target);
    if (distance <= step)
    {
        return target;
    }

    return (current < target) ?
        (uint16_t)(current + step) : (uint16_t)(current - step);
}

Motor_Status_t Motor_Init(void)
{
    uint32_t timer_clock;
    uint32_t prescaler;
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef timer;
    TIM_OCInitTypeDef output_compare;
    ADC_InitTypeDef adc;
    uint8_t channel;

    motor_initialized = 0U;
    motor_adc_initialized = 0U;
    motor_armed = 0U;
    motor_heartbeat_valid = 0U;
    for (channel = 0U; channel < MOTOR_COUNT; channel++)
    {
        motor_pulse_us[channel] = MOTOR_PWM_STOP_PULSE_US;
        motor_target_pulse_us[channel] = MOTOR_PWM_STOP_PULSE_US;
    }

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1,
                           ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    timer_clock = Motor_GetAPB1TimerClock();
    if ((timer_clock < 1000000UL) ||
        ((timer_clock % 1000000UL) != 0U) ||
        ((1000000UL / MOTOR_PWM_FREQUENCY_HZ) > 65536UL))
    {
        return MOTOR_ERR_CLOCK;
    }
    prescaler = (timer_clock / 1000000UL) - 1UL;

    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = (uint16_t)prescaler;
    timer.TIM_CounterMode = TIM_CounterMode_Up;
    timer.TIM_Period =
        (uint16_t)((1000000UL / MOTOR_PWM_FREQUENCY_HZ) - 1UL);
    timer.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &timer);

    TIM_OCStructInit(&output_compare);
    output_compare.TIM_OCMode = TIM_OCMode_PWM1;
    output_compare.TIM_OutputState = TIM_OutputState_Enable;
    output_compare.TIM_Pulse = MOTOR_PWM_STOP_PULSE_US;
    output_compare.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OC1Init(TIM2, &output_compare);
    TIM_OC2Init(TIM2, &output_compare);
    TIM_OC3Init(TIM2, &output_compare);
    TIM_OC4Init(TIM2, &output_compare);
    TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM2, ENABLE);
    TIM_GenerateEvent(TIM2, TIM_EventSource_Update);
    TIM_Cmd(TIM2, ENABLE);

    /* Hand the pins to TIM2 only once it already outputs the stop pulse,
     * so the ESCs never see a glitch or a floating line at start-up. */
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_4;
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio);

    RCC_ADCCLKConfig(RCC_PCLK2_Div6);
    ADC_StructInit(&adc);
    adc.ADC_Mode = ADC_Mode_Independent;
    adc.ADC_ScanConvMode = DISABLE;
    adc.ADC_ContinuousConvMode = DISABLE;
    adc.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    adc.ADC_DataAlign = ADC_DataAlign_Right;
    adc.ADC_NbrOfChannel = 1U;
    ADC_Init(ADC1, &adc);
    ADC_RegularChannelConfig(ADC1,
                             MOTOR_CURRENT_ADC_CHANNEL,
                             1U,
                             ADC_SampleTime_239Cycles5);
    ADC_Cmd(ADC1, ENABLE);
    /* ADC must be powered for >= 2 ADC clocks before calibration. */
    Board_DelayMs(1U);

    ADC_ResetCalibration(ADC1);
    if (Motor_WaitForCalibration(1U) == 0U)
    {
        return MOTOR_ERR_ADC_TIMEOUT;
    }

    ADC_StartCalibration(ADC1);
    if (Motor_WaitForCalibration(0U) == 0U)
    {
        return MOTOR_ERR_ADC_TIMEOUT;
    }

    motor_adc_initialized = 1U;
    motor_initialized = 1U;
    motor_last_ramp_tick = Board_GetTick();
    motor_last_stop_ms = motor_last_ramp_tick;
    return MOTOR_OK;
}

void Motor_Heartbeat(uint32_t received_ms)
{
    uint32_t state = Motor_Lock();
    uint32_t now = Board_GetTick();
    uint32_t age = now - received_ms;

    /* Reception must be after the last STOP, including across tick rollover. */
    if ((motor_initialized != 0U) && (age < MOTOR_LINK_TIMEOUT_MS) &&
        (age < (uint32_t)(now - motor_last_stop_ms)))
    {
        motor_last_heartbeat_ms = received_ms;
        motor_heartbeat_valid = 1U;
    }
    __set_PRIMASK(state);
}

Motor_Status_t Motor_TryArm(uint32_t received_ms)
{
    Motor_Status_t status;
    uint32_t state = Motor_Lock();
    uint32_t now = Board_GetTick();
    uint32_t since_stop = now - motor_last_stop_ms;
    uint32_t age = now - received_ms;

    if (motor_initialized == 0U)
    {
        status = MOTOR_ERR_NOT_INITIALIZED;
    }
    else if ((motor_heartbeat_valid == 0U) ||
             ((uint32_t)(now - motor_last_heartbeat_ms) >= MOTOR_LINK_TIMEOUT_MS) ||
             ((uint32_t)(now - motor_last_heartbeat_ms) < age) ||
             (age >= MOTOR_LINK_TIMEOUT_MS) || (age >= since_stop))
    {
        status = MOTOR_ERR_LINK;
    }
    else if ((since_stop - age) < MOTOR_STOP_HOLD_MS)
    {
        status = MOTOR_ERR_STOP_HOLD;
    }
    else
    {
#if (APP_MODE == APP_MODE_FLIGHT)
        motor_last_ramp_tick = now;
#endif
        Board_SetTickHook(Motor_SafetyTick);
        motor_armed = 1U;
        status = MOTOR_OK;
    }
    __set_PRIMASK(state);
    return status;
}

uint8_t Motor_IsArmed(void)
{
    return motor_armed;
}

Motor_Status_t Motor_SetPulseUs(Motor_Channel_t channel, uint16_t pulse_us)
{
    Motor_Status_t status;
    uint32_t irq_state;

    if (channel >= MOTOR_CHANNEL_COUNT)
    {
        return MOTOR_ERR_CHANNEL;
    }
    if ((pulse_us < MOTOR_PWM_MIN_PULSE_US) ||
        (pulse_us > MOTOR_PWM_MAX_PULSE_US))
    {
        return MOTOR_ERR_PULSE_RANGE;
    }

    status = Motor_LockArmed(&irq_state);
    if (status != MOTOR_OK)
    {
        return status;
    }
    motor_target_pulse_us[channel] = pulse_us;
    __set_PRIMASK(irq_state);
    return MOTOR_OK;
}

Motor_Status_t Motor_SetPulseUsImmediate(Motor_Channel_t channel,
                                         uint16_t pulse_us)
{
    Motor_Status_t status;
    uint32_t irq_state;

    if (channel >= MOTOR_CHANNEL_COUNT)
    {
        return MOTOR_ERR_CHANNEL;
    }
    if ((pulse_us < MOTOR_PWM_MIN_PULSE_US) ||
        (pulse_us > MOTOR_PWM_MAX_PULSE_US))
    {
        return MOTOR_ERR_PULSE_RANGE;
    }

    status = Motor_LockArmed(&irq_state);
    if (status != MOTOR_OK)
    {
        return status;
    }
    motor_target_pulse_us[channel] = pulse_us;
    motor_pulse_us[channel] = pulse_us;
    Motor_SetCompare(channel, pulse_us);
    motor_last_ramp_tick = Board_GetTick();
    __set_PRIMASK(irq_state);
    return MOTOR_OK;
}

Motor_Status_t Motor_SetAllPulseUs(uint16_t pulse_us)
{
    Motor_Channel_t channel;
    Motor_Status_t status;

    for (channel = MOTOR_CH1; channel < MOTOR_CHANNEL_COUNT; channel++)
    {
        status = Motor_SetPulseUs(channel, pulse_us);
        if (status != MOTOR_OK)
        {
            return status;
        }
    }

    return MOTOR_OK;
}

Motor_Status_t Motor_WriteAllImmediate(const uint16_t pulse_us[MOTOR_CHANNEL_COUNT])
{
    Motor_Status_t status;
    uint32_t irq_state;
    uint8_t channel;

    if (pulse_us == 0)
    {
        return MOTOR_ERR_ARGUMENT;
    }
    for (channel = 0U; channel < MOTOR_COUNT; channel++)
    {
        if ((pulse_us[channel] < MOTOR_PWM_MIN_PULSE_US) ||
            (pulse_us[channel] > MOTOR_PWM_MAX_PULSE_US))
        {
            return MOTOR_ERR_PULSE_RANGE;
        }
    }
    status = Motor_LockArmed(&irq_state);
    if (status != MOTOR_OK)
    {
        return status;
    }
    /* IRQ masking cannot stop a timer overflow. Prevent a partial transfer
     * from the four CCR preloads if the frame wraps during these writes. */
    TIM_UpdateDisableConfig(TIM2, ENABLE);
    for (channel = 0U; channel < MOTOR_COUNT; channel++)
    {
        motor_target_pulse_us[channel] = pulse_us[channel];
        motor_pulse_us[channel] = pulse_us[channel];
        Motor_SetCompare((Motor_Channel_t)channel, pulse_us[channel]);
    }
    TIM_UpdateDisableConfig(TIM2, DISABLE);
    motor_last_ramp_tick = Board_GetTick();
    __set_PRIMASK(irq_state);
    return MOTOR_OK;
}

Motor_Status_t Motor_Update(void)
{
    Motor_Status_t status;
    uint32_t irq_state;
    uint32_t current_tick;
    uint8_t channel;

    status = Motor_LockArmed(&irq_state);
    if (status != MOTOR_OK)
    {
        return (status == MOTOR_ERR_DISARMED) ? MOTOR_OK : status;
    }

    current_tick = Board_GetTick();
    if ((uint32_t)(current_tick - motor_last_ramp_tick) >=
        MOTOR_PWM_RAMP_INTERVAL_MS)
    {
        motor_last_ramp_tick = current_tick;
        for (channel = MOTOR_CH1; channel < MOTOR_CHANNEL_COUNT; channel++)
        {
            uint16_t step = (motor_target_pulse_us[channel] <
                             motor_pulse_us[channel]) ?
                MOTOR_PWM_RAMP_DOWN_STEP_US : MOTOR_PWM_RAMP_UP_STEP_US;

            motor_pulse_us[channel] = Motor_ApproachPulse(
                motor_pulse_us[channel], motor_target_pulse_us[channel], step);
            Motor_SetCompare((Motor_Channel_t)channel, motor_pulse_us[channel]);
        }
    }
    __set_PRIMASK(irq_state);
    return MOTOR_OK;
}

static void Motor_StopLocked(uint32_t now_ms)
{
    uint8_t channel;

    if (motor_initialized != 0U)
    {
        TIM_UpdateDisableConfig(TIM2, ENABLE);
        for (channel = 0U; channel < MOTOR_COUNT; channel++)
        {
            motor_pulse_us[channel] = MOTOR_PWM_STOP_PULSE_US;
            motor_target_pulse_us[channel] = MOTOR_PWM_STOP_PULSE_US;
            Motor_SetCompare((Motor_Channel_t)channel, MOTOR_PWM_STOP_PULSE_US);
        }
        TIM_UpdateDisableConfig(TIM2, DISABLE);
        motor_last_ramp_tick = now_ms;
    }
}

void Motor_Stop(void)
{
    uint32_t state = Motor_Lock();

    Motor_StopLocked(Board_GetTick());
    __set_PRIMASK(state);
}

void Motor_Disarm(void)
{
    uint32_t state = Motor_Lock();
    uint32_t now = Board_GetTick();

    motor_armed = 0U;
    motor_heartbeat_valid = 0U;
    motor_last_stop_ms = now;
    Motor_StopLocked(now);
    __set_PRIMASK(state);
}

Motor_Status_t Motor_Arm(void)
{
    uint32_t start_tick;

    if (motor_initialized == 0U)
    {
        return MOTOR_ERR_NOT_INITIALIZED;
    }

    Motor_Disarm();
    start_tick = Board_GetTick();
    while ((uint32_t)(Board_GetTick() - start_tick) < MOTOR_ESC_ARM_TIME_MS)
    {
        Board_DelayMs(1U);
    }

    return MOTOR_OK;
}

Motor_Status_t Motor_ReadCurrentRaw(uint16_t *raw_value)
{
    uint32_t timeout = MOTOR_ADC_TIMEOUT;

    if (raw_value == 0)
    {
        return MOTOR_ERR_ARGUMENT;
    }
    if (motor_adc_initialized == 0U)
    {
        return MOTOR_ERR_NOT_INITIALIZED;
    }

    ADC_ClearFlag(ADC1, ADC_FLAG_EOC);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while ((ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET) &&
           (timeout > 0U))
    {
        timeout--;
    }
    if (timeout == 0U)
    {
        return MOTOR_ERR_ADC_TIMEOUT;
    }

    *raw_value = (uint16_t)(ADC_GetConversionValue(ADC1) &
                            MOTOR_CURRENT_ADC_MAX);
    return MOTOR_OK;
}

Motor_Status_t Motor_ReadCurrentMillivolts(uint16_t *millivolts)
{
    uint16_t raw_value;
    Motor_Status_t status;

    if (millivolts == 0)
    {
        return MOTOR_ERR_ARGUMENT;
    }

    status = Motor_ReadCurrentRaw(&raw_value);
    if (status != MOTOR_OK)
    {
        return status;
    }

    *millivolts = (uint16_t)(((uint32_t)raw_value *
                              MOTOR_ADC_REFERENCE_MV) /
                             MOTOR_CURRENT_ADC_MAX);
    return MOTOR_OK;
}

uint16_t Motor_GetActualPulseUs(Motor_Channel_t channel)
{
    if (channel >= MOTOR_CHANNEL_COUNT)
    {
        return 0U;
    }
    return motor_pulse_us[channel];
}
