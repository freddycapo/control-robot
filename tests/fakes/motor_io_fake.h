#ifndef MOTOR_IO_FAKE_H
#define MOTOR_IO_FAKE_H

#include "pasqualo-firmware/interfaces/motor_io.h"

typedef struct {
    int16_t duty_permille[MOTOR_CHANNEL_COUNT];
    uint32_t encoder_count[MOTOR_CHANNEL_COUNT];
} motor_io_fake_t;

motor_io_status_t motor_io_fake_init(motor_io_fake_t *fake);
motor_io_t motor_io_fake_make(motor_io_fake_t *fake);
motor_io_status_t motor_io_fake_set_encoder(motor_io_fake_t *fake,
                                             motor_channel_t channel,
                                             uint32_t *count);

#endif /* MOTOR_IO_FAKE_H */
