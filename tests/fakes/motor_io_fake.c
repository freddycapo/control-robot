#include "motor_io_fake.h"

static motor_io_status_t fake_set_duty(void *ctx, motor_channel_t channel,
                                       int16_t duty_permille)
{
    motor_io_fake_t *fake = ctx;
    if (fake == NULL || (unsigned)channel >= (unsigned)MOTOR_CHANNEL_COUNT ||
        duty_permille < -MOTOR_DUTY_MAX_PERMILLE ||
        duty_permille > MOTOR_DUTY_MAX_PERMILLE) {
        return MOTOR_IO_INVALID_ARG;
    }

    fake->duty_permille[channel] = duty_permille;
    return MOTOR_IO_OK;
}

static motor_io_status_t fake_read_encoder(void *ctx, motor_channel_t channel,
                                           uint32_t *count)
{
    motor_io_fake_t *fake = ctx;
    if (fake == NULL || count == NULL ||
        (unsigned)channel >= (unsigned)MOTOR_CHANNEL_COUNT) {
        return MOTOR_IO_INVALID_ARG;
    }

    *count = fake->encoder_count[channel];
    return MOTOR_IO_OK;
}

motor_io_status_t motor_io_fake_init(motor_io_fake_t *fake)
{
    if (fake == NULL) {
        return MOTOR_IO_INVALID_ARG;
    }

    *fake = (motor_io_fake_t){0};
    return MOTOR_IO_OK;
}

motor_io_t motor_io_fake_make(motor_io_fake_t *fake)
{
    return (motor_io_t){
        .ctx = fake,
        .set_duty = fake_set_duty,
        .read_encoder = fake_read_encoder,
    };
}

motor_io_status_t motor_io_fake_set_encoder(motor_io_fake_t *fake,
                                             motor_channel_t channel,
                                             uint32_t *count)
{
    if (fake == NULL || count == NULL ||
        (unsigned)channel >= (unsigned)MOTOR_CHANNEL_COUNT) {
        return MOTOR_IO_INVALID_ARG;
    }

    fake->encoder_count[channel] = *count;
    return MOTOR_IO_OK;
}
