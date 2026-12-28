# Quadrotor-STM32-Flight-Control

[![build](https://github.com/sifeddine-mekroud13/Quadrotor-STM32-Flight-Control/actions/workflows/build.yml/badge.svg)](https://github.com/sifeddine-mekroud13/Quadrotor-STM32-Flight-Control/actions/workflows/build.yml)

A small, bare-metal flight controller for an X quadcopter on an STM32F411
"BlackPill". It's written directly against the registers (no HAL, no RTOS),
with just enough code to fly in self-levelling (angle) mode.

![Bsc degree project](drone.jpeg)

## How it works

The control loop runs at 500 Hz:

1. Read the MPU6050 (accel + gyro) over I2C
2. Estimate roll and pitch with a complementary filter
3. Read the sticks from a PPM receiver
4. Angle loop (P) turns the stick angle into a target rate, then the rate
   loop (PID) runs on roll, pitch and yaw
5. Mix into four motor outputs, sent as 400 Hz PWM to the ESCs

Safety:

- Arming needs the arm switch (CH5) on, throttle at the bottom, and the switch
  must have been seen off at least once since power up.
- If no PPM frame arrives for 100 ms the motors stop (failsafe).
- If the IMU stops responding the motors stop.

## Hardware

| Part     | Used here                                        |
|----------|--------------------------------------------------|
| MCU      | STM32F411CEU6 BlackPill (25 MHz crystal)        |
| IMU      | MPU6050 (GY-521 module)                          |
| Receiver | any receiver with PPM / CPPM output, 5+ channels |
| ESCs     | standard PWM ESCs (1000-2000 us)                 |

### Wiring

| Signal       | Pin  |
|--------------|------|
| MPU6050 SCL  | PB6  |
| MPU6050 SDA  | PB7  |
| PPM in       | PA1  |
| Motor 1      | PA6  |
| Motor 2      | PA7  |
| Motor 3      | PB0  |
| Motor 4      | PB1  |
| Status LED   | PC13 (onboard) |

Mount the MPU6050 flat with its X arrow pointing forward.

### Motor layout (top view)

```
    M4 (CW)     M1 (CCW)
          \     /
           \   /        front
            \ /           ^
            / \           |
           /   \
          /     \
    M3 (CCW)    M2 (CW)
```

### Radio

Channel order is AETR: CH1 roll, CH2 pitch, CH3 throttle, CH4 yaw, CH5 arm
switch. Change it in `src/config.h` if your radio is different.

## LED

| Pattern    | Meaning                          |
|------------|----------------------------------|
| solid      | gyro calibration (boot), or armed |
| slow blink | disarmed, radio OK               |
| fast blink | no radio signal, or IMU error    |

## Build and flash

Requires `arm-none-eabi-gcc` (the Arm GNU toolchain) and `make`.

```sh
make            # build/quad.bin
make flash      # ST-Link, needs st-flash
make dfu        # USB, hold BOOT0 and tap NRST first, needs dfu-util
```

Keep the quad still during the first second after power up while the gyro is
calibrated.

## Tests

The filter, controller, mixer and PPM decoder don't touch any registers, so
they also build on a PC with plain gcc:

```sh
make test
```

This runs two things:

- `tests/unit_tests.c`: PID limits and anti-windup, mixer signs and
  saturation, PPM decoding (glitches, short frames, extra channels), and the
  attitude filter sign convention.
- `tests/flight_sim.c`: the same filter, controller and mixer flying a simple
  quad model with sensor noise and motor lag. It checks level hold, roll and
  pitch steps, recovery from a 25 deg knock and yaw rate tracking.

```
level hold:       roll 0.04  pitch 0.02
roll step 20:     final 19.98  peak 20.00  settled in 0.46 s
pitch step -15:   final -14.96  peak -15.00
recover from 25:  final 0.07
yaw rate 90:      final 91.0 deg/s
```

`./build/flight_sim --csv > trace.csv` dumps the full trace if you want to
plot it. The model is rough (decoupled axes, small angles), so it catches
sign errors and unstable gains, but the real tuning still happens on the quad.

## Code layout

```
src/
  main.c       control loop, arming, failsafe
  config.h     every tunable value is here
  control.c    angle loop + rate PIDs
  attitude.c   complementary filter
  pid.c        PID controller
  mixer.c      quad X mixer
  ppm.c        PPM frame decoding
  rc.c         PPM capture (TIM2) and stick scaling
  motors.c     ESC PWM (TIM3)
  mpu6050.c    IMU setup, gyro calibration, reading
  i2c.c        blocking I2C1 driver
  board.c      clock (96 MHz), 1 ms tick, LED
  startup.c    vector table and reset handler
tests/         host tests and flight sim
stm32f411ce.ld linker script
lib/cmsis/     CMSIS core and STM32F4 device headers
```

## First flight checklist

1. **Props off.** Power up, check the LED goes to slow blink when the radio is on.
2. Tilt the quad by hand while armed with a little throttle: the motors on the
   side that goes down should speed up.
3. Check each motor's position and spin direction against the diagram.
4. Check the stick directions: roll right should speed up the left motors,
   pitch forward should speed up the rear motors, yaw right should speed up M1
   and M3.
5. With props on, do the first hover tethered or over grass and tune the gains
   in `config.h`. Raise `RATE_RP_P` until it starts to oscillate, then back off
   about 30%.

## Limitations

This is meant to stay simple, so there is no battery monitoring, no
configurator or telemetry, no DShot, and no rate (acro) mode. Yaw drifts
slowly because it only holds a rate, not a heading.

## License

MIT, see [LICENSE](LICENSE). The CMSIS headers in `lib/cmsis` are from Arm and
ST under the Apache 2.0 license, their license files are next to them.
