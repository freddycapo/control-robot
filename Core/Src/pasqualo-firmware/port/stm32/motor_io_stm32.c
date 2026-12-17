#include "pasqualo-firmware/port/stm32/motor_io_stm32.h"

#include "main.h"
#include "tim.h"

typedef struct {
    TIM_HandleTypeDef *pwm_timer;
    TIM_HandleTypeDef *encoder_timers[MOTOR_CHANNEL_COUNT];
} motor_io_stm32_t;

static GPIO_TypeDef *direction_port(motor_channel_t channel, uint8_t input)
{
    if (channel == MOTOR_CHANNEL_A) {
        return input == 0 ? M_IN1_GPIO_Port : M_IN2_GPIO_Port;
    }

    return input == 0 ? M_IN3_GPIO_Port : M_IN4_GPIO_Port;
}

static uint16_t direction_pin(motor_channel_t channel, uint8_t input)
{
    if (channel == MOTOR_CHANNEL_A) {
        return input == 0 ? M_IN1_Pin : M_IN2_Pin;
    }

    return input == 0 ? M_IN3_Pin : M_IN4_Pin;
}

static motor_io_status_t stm32_set_duty(void *ctx, motor_channel_t channel,
                                        int16_t duty_permille)
{
    motor_io_stm32_t *stm32 = ctx;
    if (stm32 == NULL || stm32->pwm_timer == NULL ||
        (unsigned)channel >= (unsigned)MOTOR_CHANNEL_COUNT ||
        duty_permille < -MOTOR_DUTY_MAX_PERMILLE ||
        duty_permille > MOTOR_DUTY_MAX_PERMILLE) {
        return MOTOR_IO_INVALID_ARG;
    }

    const uint32_t pwm_channel =
        channel == MOTOR_CHANNEL_A ? TIM_CHANNEL_1 : TIM_CHANNEL_2;
    const uint32_t period = __HAL_TIM_GET_AUTORELOAD(stm32->pwm_timer);
    uint32_t magnitude = (uint32_t)duty_permille;
    if (duty_permille < 0) {
        magnitude = (uint32_t)(-(int32_t)duty_permille);
    }

    if (HAL_TIM_PWM_Stop(stm32->pwm_timer, pwm_channel) != HAL_OK) {
        return MOTOR_IO_ERR;
    }
    __HAL_TIM_SET_COMPARE(stm32->pwm_timer, pwm_channel, 0);

    GPIO_PinState input1 = GPIO_PIN_RESET;
    GPIO_PinState input2 = GPIO_PIN_RESET;
    if (duty_permille > 0) {
        input1 = GPIO_PIN_SET;
    } else if (duty_permille < 0) {
        input2 = GPIO_PIN_SET;
    }

    HAL_GPIO_WritePin(direction_port(channel, 0), direction_pin(channel, 0),
                      input1);
    HAL_GPIO_WritePin(direction_port(channel, 1), direction_pin(channel, 1),
                      input2);

    const uint32_t compare =
        (uint32_t)(((uint64_t)period * magnitude) /
                   MOTOR_DUTY_MAX_PERMILLE);
    __HAL_TIM_SET_COMPARE(stm32->pwm_timer, pwm_channel, compare);
    if (HAL_TIM_PWM_Start(stm32->pwm_timer, pwm_channel) != HAL_OK) {
        return MOTOR_IO_ERR;
    }

    return MOTOR_IO_OK;
}

static motor_io_status_t stm32_read_encoder(void *ctx, motor_channel_t channel,
                                            uint32_t *count)
{
    motor_io_stm32_t *stm32 = ctx;
    if (stm32 == NULL || count == NULL ||
        (unsigned)channel >= (unsigned)MOTOR_CHANNEL_COUNT ||
        stm32->encoder_timers[channel] == NULL) {
        return MOTOR_IO_INVALID_ARG;
    }

    *count = __HAL_TIM_GET_COUNTER(stm32->encoder_timers[channel]);
    return MOTOR_IO_OK;
}

motor_io_t motor_io_stm32_make(void)
{
    static motor_io_stm32_t stm32 = {
        .pwm_timer = &htim4,
        .encoder_timers = {&htim2, &htim3},
    };

    return (motor_io_t){
        .ctx = &stm32,
        .set_duty = stm32_set_duty,
        .read_encoder = stm32_read_encoder,
    };
}
