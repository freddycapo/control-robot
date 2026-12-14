#ifndef MOTOR_IO_H
#define MOTOR_IO_H

#include <stdint.h>
#include <stddef.h>

typedef enum {
    MOTOR_IO_OK = 0,
    MOTOR_IO_ERR,
    MOTOR_IO_INVALID_ARG,
} motor_io_status_t;

typedef enum {
    MOTOR_CHANNEL_A = 0,
    MOTOR_CHANNEL_B,
    MOTOR_CHANNEL_COUNT,
} motor_channel_t;

#define MOTOR_DUTY_MAX_PERMILLE (1000)

/*
 * duty_permille is signed: the sign selects direction and the magnitude
 * selects PWM duty. Encoder values are raw hardware counter snapshots.
 */
typedef struct {
    void *ctx;
    motor_io_status_t (*set_duty)(void *ctx, motor_channel_t channel,
                                  int16_t duty_permille);
    motor_io_status_t (*read_encoder)(void *ctx, motor_channel_t channel,
                                      uint32_t *count);
} motor_io_t;

static inline motor_io_status_t motor_io_set_duty(const motor_io_t *io,
                                                   motor_channel_t channel,
                                                   int16_t duty_permille)
{
    if (io == NULL || io->set_duty == NULL ||
        (unsigned)channel >= (unsigned)MOTOR_CHANNEL_COUNT ||
        duty_permille < -MOTOR_DUTY_MAX_PERMILLE ||
        duty_permille > MOTOR_DUTY_MAX_PERMILLE) {
        return MOTOR_IO_INVALID_ARG;
    }

    return io->set_duty(io->ctx, channel, duty_permille);
}

static inline motor_io_status_t motor_io_read_encoder(const motor_io_t *io,
                                                       motor_channel_t channel,
                                                       uint32_t *count)
{
    if (io == NULL || io->read_encoder == NULL || count == NULL ||
        (unsigned)channel >= (unsigned)MOTOR_CHANNEL_COUNT) {
        return MOTOR_IO_INVALID_ARG;
    }

    return io->read_encoder(io->ctx, channel, count);
}

#endif /* MOTOR_IO_H */
