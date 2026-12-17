#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dma.h"
#include "gpio.h"
#include "main.h"
#include "pasqualo-firmware/interfaces/motor_io.h"
#include "pasqualo-firmware/port/stm32/motor_io_stm32.h"
#include "tim.h"
#include "usart.h"

#define SERIAL_LINE_SIZE 64U
#define SERIAL_TIMEOUT_MS 1U
#define SERIAL_TX_TIMEOUT_MS 100U
#define SAMPLE_PERIOD_MS 100U
#define RUN_DURATION_MIN_MS 100U
#define RUN_DURATION_MAX_MS 10000U
#define ENCODER_A_MODULUS UINT64_C(0x100000000)
#define ENCODER_B_MODULUS UINT64_C(0x10000)

void SystemClock_Config(void);

static motor_io_t motors;
static char serial_line[SERIAL_LINE_SIZE];
static size_t serial_line_length;

static void serial_write(const char *text)
{
    const size_t length = strlen(text);
    if (HAL_UART_Transmit(&huart1, (uint8_t *)text, (uint16_t)length,
                          SERIAL_TX_TIMEOUT_MS) != HAL_OK) {
        Error_Handler();
    }
}

static void serial_printf(const char *format, ...)
{
    char buffer[192];
    va_list args;
    va_start(args, format);
    const int length = vsnprintf(buffer, sizeof buffer, format, args);
    va_end(args);

    if (length < 0 || (size_t)length >= sizeof buffer) {
        Error_Handler();
    }
    serial_write(buffer);
}

static bool serial_read_line(char *line, size_t capacity)
{
    uint8_t byte;
    const HAL_StatusTypeDef status =
        HAL_UART_Receive(&huart1, &byte, 1, SERIAL_TIMEOUT_MS);
    if (status == HAL_TIMEOUT) {
        return false;
    }
    if (status != HAL_OK) {
        Error_Handler();
    }

    if (byte == '\r') {
        return false;
    }
    if (byte == '\n') {
        line[serial_line_length] = '\0';
        serial_line_length = 0;
        return true;
    }
    if (serial_line_length + 1U >= capacity) {
        serial_line_length = 0;
        serial_write("#ERR,line_too_long\r\n");
        return false;
    }

    serial_line[serial_line_length++] = (char)byte;
    return false;
}

static bool parse_integer(char **cursor, long *value)
{
    while (**cursor == ' ' || **cursor == '\t') {
        ++*cursor;
    }

    errno = 0;
    char *end = NULL;
    const long parsed = strtol(*cursor, &end, 10);
    if (end == *cursor || errno == ERANGE) {
        return false;
    }

    *cursor = end;
    *value = parsed;
    return true;
}

static bool parse_run_command(char *line, int16_t *duty_a,
                              int16_t *duty_b, uint32_t *duration_ms)
{
    if (strncmp(line, "RUN", 3) != 0 ||
        (line[3] != ' ' && line[3] != '\t')) {
        return false;
    }

    char *cursor = &line[3];
    long parsed_a;
    long parsed_b;
    long parsed_duration;
    if (!parse_integer(&cursor, &parsed_a) ||
        !parse_integer(&cursor, &parsed_b) ||
        !parse_integer(&cursor, &parsed_duration)) {
        return false;
    }
    while (*cursor == ' ' || *cursor == '\t') {
        ++cursor;
    }
    if (*cursor != '\0' ||
        parsed_a < -MOTOR_DUTY_MAX_PERMILLE ||
        parsed_a > MOTOR_DUTY_MAX_PERMILLE ||
        parsed_b < -MOTOR_DUTY_MAX_PERMILLE ||
        parsed_b > MOTOR_DUTY_MAX_PERMILLE ||
        parsed_duration < RUN_DURATION_MIN_MS ||
        parsed_duration > RUN_DURATION_MAX_MS) {
        return false;
    }

    *duty_a = (int16_t)parsed_a;
    *duty_b = (int16_t)parsed_b;
    *duration_ms = (uint32_t)parsed_duration;
    return true;
}

static int64_t encoder_delta(uint32_t current, uint32_t previous,
                             uint64_t modulus)
{
    int64_t delta = (int64_t)current - (int64_t)previous;
    const int64_t half_range = (int64_t)(modulus / 2U);
    if (delta > half_range) {
        delta -= (int64_t)modulus;
    } else if (delta < -half_range) {
        delta += (int64_t)modulus;
    }
    return delta;
}

static void set_motor_duties(int16_t duty_a, int16_t duty_b)
{
    const motor_io_status_t status_a =
        motor_io_set_duty(&motors, MOTOR_CHANNEL_A, duty_a);
    const motor_io_status_t status_b =
        motor_io_set_duty(&motors, MOTOR_CHANNEL_B, duty_b);
    if (status_a != MOTOR_IO_OK || status_b != MOTOR_IO_OK) {
        (void)motor_io_set_duty(&motors, MOTOR_CHANNEL_A, 0);
        (void)motor_io_set_duty(&motors, MOTOR_CHANNEL_B, 0);
        Error_Handler();
    }
}

static void start_run(int16_t duty_a, int16_t duty_b, uint32_t duration_ms,
                      uint32_t *started_at, uint32_t *sampled_at,
                      uint32_t *previous_a, uint32_t *previous_b,
                      bool *active)
{
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    *previous_a = 0;
    *previous_b = 0;
    *started_at = HAL_GetTick();
    *sampled_at = *started_at;
    set_motor_duties(duty_a, duty_b);
    *active = true;
    serial_printf("#RUN,%d,%d,%lu\r\n", duty_a, duty_b,
                  (unsigned long)duration_ms);
}

static void stop_run(bool *active)
{
    set_motor_duties(0, 0);
    *active = false;
    serial_write("#STOP\r\n");
}

static void collect_sample(int16_t duty_a, int16_t duty_b,
                           uint32_t started_at, uint32_t *sampled_at,
                           uint32_t *previous_a, uint32_t *previous_b)
{
    uint32_t count_a;
    uint32_t count_b;
    if (motor_io_read_encoder(&motors, MOTOR_CHANNEL_A, &count_a) != MOTOR_IO_OK ||
        motor_io_read_encoder(&motors, MOTOR_CHANNEL_B, &count_b) != MOTOR_IO_OK) {
        set_motor_duties(0, 0);
        Error_Handler();
    }

    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed_sample_ms = now - *sampled_at;
    const int64_t delta_a =
        encoder_delta(count_a, *previous_a, ENCODER_A_MODULUS);
    const int64_t delta_b =
        encoder_delta(count_b, *previous_b, ENCODER_B_MODULUS);
    const int64_t ticks_per_second_a =
        (delta_a * 1000) / (int64_t)elapsed_sample_ms;
    const int64_t ticks_per_second_b =
        (delta_b * 1000) / (int64_t)elapsed_sample_ms;

    serial_printf("%lu,%d,%d,%lu,%lu,%lld,%lld,%lld,%lld\r\n",
                  (unsigned long)(now - started_at), duty_a, duty_b,
                  (unsigned long)count_a, (unsigned long)count_b,
                  (long long)delta_a, (long long)delta_b,
                  (long long)ticks_per_second_a,
                  (long long)ticks_per_second_b);

    *sampled_at = now;
    *previous_a = count_a;
    *previous_b = count_b;
}

static void handle_command(char *line, uint32_t *started_at,
                           uint32_t *sampled_at, uint32_t *previous_a,
                           uint32_t *previous_b, int16_t *duty_a,
                           int16_t *duty_b, uint32_t *duration_ms,
                           bool *active)
{
    if (strcmp(line, "STOP") == 0) {
        stop_run(active);
        return;
    }

    int16_t requested_a;
    int16_t requested_b;
    uint32_t requested_duration;
    if (!parse_run_command(line, &requested_a, &requested_b,
                           &requested_duration)) {
        serial_write("#ERR,command\r\n");
        return;
    }

    *duty_a = requested_a;
    *duty_b = requested_b;
    *duration_ms = requested_duration;
    start_run(*duty_a, *duty_b, *duration_ms, started_at, sampled_at,
              previous_a, previous_b, active);
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();
    MX_USART1_UART_Init();

    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    }

    motors = motor_io_stm32_make();
    set_motor_duties(0, 0);

    serial_write("#motor_calibration,USART1,921600\r\n");
    serial_write("#commands: RUN <dutyA> <dutyB> <duration_ms>; STOP\r\n");
    serial_write("#duty is signed permille; duration range is 100..10000 ms\r\n");
    serial_write("elapsed_ms,duty_a_permille,duty_b_permille,encoder_a_ticks,"
                 "encoder_b_ticks,delta_a_ticks,delta_b_ticks,ticks_s_a,"
                 "ticks_s_b\r\n");
    serial_write("#READY\r\n");

    uint32_t started_at = 0;
    uint32_t sampled_at = 0;
    uint32_t previous_a = 0;
    uint32_t previous_b = 0;
    uint32_t duration_ms = 0;
    int16_t duty_a = 0;
    int16_t duty_b = 0;
    bool active = false;

    while (1) {
        if (serial_read_line(serial_line, sizeof serial_line)) {
            handle_command(serial_line, &started_at, &sampled_at,
                           &previous_a, &previous_b, &duty_a, &duty_b,
                           &duration_ms, &active);
        }

        if (!active) {
            continue;
        }

        const uint32_t now = HAL_GetTick();
        if (now - started_at >= duration_ms) {
            set_motor_duties(0, 0);
            active = false;
            serial_printf("#END,%lu\r\n",
                          (unsigned long)(now - started_at));
        } else if (now - sampled_at >= SAMPLE_PERIOD_MS) {
            collect_sample(duty_a, duty_b, started_at, &sampled_at,
                           &previous_a, &previous_b);
        }
    }
}
