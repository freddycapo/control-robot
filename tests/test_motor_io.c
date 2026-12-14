#include <assert.h>
#include <stdint.h>

#include "fakes/motor_io_fake.h"

static void test_duty_commands(void)
{
    motor_io_fake_t fake;
    assert(motor_io_fake_init(&fake) == MOTOR_IO_OK);
    motor_io_t io = motor_io_fake_make(&fake);

    assert(motor_io_set_duty(&io, MOTOR_CHANNEL_A, 375) == MOTOR_IO_OK);
    assert(fake.duty_permille[MOTOR_CHANNEL_A] == 375);

    assert(motor_io_set_duty(&io, MOTOR_CHANNEL_B, -MOTOR_DUTY_MAX_PERMILLE)
           == MOTOR_IO_OK);
    assert(fake.duty_permille[MOTOR_CHANNEL_B] == -MOTOR_DUTY_MAX_PERMILLE);

    assert(motor_io_set_duty(&io, MOTOR_CHANNEL_A,
                             MOTOR_DUTY_MAX_PERMILLE + 1)
           == MOTOR_IO_INVALID_ARG);
    assert(fake.duty_permille[MOTOR_CHANNEL_A] == 375);
}

static void test_encoder_commands(void)
{
    motor_io_fake_t fake;
    assert(motor_io_fake_init(&fake) == MOTOR_IO_OK);
    motor_io_t io = motor_io_fake_make(&fake);
    uint32_t count = 123456U;

    assert(motor_io_fake_set_encoder(&fake, MOTOR_CHANNEL_B, &count)
           == MOTOR_IO_OK);
    assert(motor_io_read_encoder(&io, MOTOR_CHANNEL_B, &count) == MOTOR_IO_OK);
    assert(count == 123456U);
}

static void test_invalid_arguments(void)
{
    motor_io_fake_t fake;
    assert(motor_io_fake_init(&fake) == MOTOR_IO_OK);
    motor_io_t io = motor_io_fake_make(&fake);
    uint32_t count = 0;

    assert(motor_io_set_duty(0, MOTOR_CHANNEL_A, 0) == MOTOR_IO_INVALID_ARG);
    assert(motor_io_set_duty(&io, MOTOR_CHANNEL_COUNT, 0)
           == MOTOR_IO_INVALID_ARG);
    assert(motor_io_set_duty(&io, (motor_channel_t)-1, 0)
           == MOTOR_IO_INVALID_ARG);
    assert(motor_io_read_encoder(&io, MOTOR_CHANNEL_A, 0)
           == MOTOR_IO_INVALID_ARG);
    assert(motor_io_fake_set_encoder(0, MOTOR_CHANNEL_A, &count)
           == MOTOR_IO_INVALID_ARG);
    assert(motor_io_read_encoder(&io, MOTOR_CHANNEL_COUNT, &count)
           == MOTOR_IO_INVALID_ARG);
    assert(motor_io_fake_init(0) == MOTOR_IO_INVALID_ARG);
}

int main(void)
{
    test_duty_commands();
    test_encoder_commands();
    test_invalid_arguments();
    return 0;
}
