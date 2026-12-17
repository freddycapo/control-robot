# Motor calibration data collection

This PlatformIO environment runs a temporary motor-calibration application
without changing the normal `dev` firmware:

```sh
pio run -e motor-calibration
pio run -e motor-calibration -t upload
pio device monitor -e motor-calibration
```

Connect a 3.3 V USB-to-UART adapter to USART1: PA9 (STM32 TX) to adapter RX,
PA10 (STM32 RX) to adapter TX, and GND to GND. The serial format is 8-N-1 at
921600 baud. Do not connect a 5 V UART signal to the STM32 pins.

The application expects motor A on L298N IN1/IN2 and ENA, motor B on IN3/IN4
and ENB. The PWM outputs are TIM4 CH1/PB6 for ENA and TIM4 CH2/PB7 for ENB.
Encoder A is expected on TIM2 (PA0/PA1), encoder B on TIM3 (PA6/PA7).
Remove the L298N ENA/ENB jumpers when using the STM32 PWM outputs. Verify this
pin mapping against the actual wiring before powering the motors.

Send newline-terminated commands over USART1:

```text
RUN <dutyA_permille> <dutyB_permille> <duration_ms>
STOP
```

For example, `RUN 250 0 3000` drives motor A at +25% duty for at most 3 seconds
while motor B stays stopped. Duty values range from -1000 to +1000; negative
values reverse direction. Each run is time-limited to 100..10000 ms and stops
automatically. `STOP` stops both motors immediately. Start with the wheels
raised and low duty values.

While a run is active, the board sends one CSV row about every 100 ms:

```text
elapsed_ms,duty_a_permille,duty_b_permille,encoder_a_ticks,encoder_b_ticks,delta_a_ticks,delta_b_ticks,ticks_s_a,ticks_s_b
```

The speed columns are signed encoder ticks per second, not RPM. Convert them to
RPM only after determining the encoder counts per wheel revolution, including
any gearbox ratio. For a steady-state PWM/speed point, use rows after the motor
has had time to accelerate. Record the CSV output from the serial monitor for
analysis; the comment lines beginning with `#` are status messages.
