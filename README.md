# Arduino PID Line Follower

Firmware for a line-following robot with an Arduino Uno, five digital line sensors, and an L298N motor driver. The firmware reads the sensors every 10 ms, adjusts the PWM on both sides using PID, and reports status over serial at 115200 baud.

## Wiring

### Five-sensor array

Viewed in the direction of travel, the sensors are ordered `OUT1` through `OUT5` from left to right by default.

| Sensor output | Arduino Uno pin | Position weight |
| --- | --- | --- |
| OUT1 | A0 | -2 |
| OUT2 | A1 | -1 |
| OUT3 | A2 | 0 |
| OUT4 | A3 | +1 |
| OUT5 | A4 | +2 |

By default, a `LOW` signal means the sensor detects the line. Set `LINE_ACTIVE_LEVEL = HIGH` if the sensors output `HIGH` over the line. If `OUT1` is the rightmost sensor, set `OUT1_IS_LEFTMOST = false` to reverse the sign of the error. [Sensor configuration](include/robot_config.h)

### L298N motor driver

| L298N input | Arduino Uno pin | Side |
| --- | --- | --- |
| IN1 | D3 | Right |
| IN2 | D5 | Right |
| IN3 | D6 | Left |
| IN4 | D9 | Left |

Connect the right-side motors to `OUT1`/`OUT2` and the left-side motors to `OUT3`/`OUT4` on the L298N. Enable both channels through `ENA` and `ENB` on the module, and connect the grounds of the Arduino, sensor array, and motor driver.

By default, `D3` drives PWM on the right and `D9` drives PWM on the left. The other input on each channel stays `LOW`. If either side runs backward, toggle `LEFT_REVERSED` or `RIGHT_REVERSED` for that side. [Motor control](src/motor.cpp)

## Operating modes

Set the configuration constants for the desired mode, then upload the firmware again. After power-on or reset, the firmware waits 1.5 seconds before starting the selected mode. [Robot configuration](include/robot_config.h)

| Mode | `SENSOR_ONLY` | `MOTOR_TEST_PWM` | Behavior |
| --- | --- | --- | --- |
| Line following (default) | `false` | `0` | Reads the sensors and steers using PID. |
| Sensor check | `true` | `0` | Reports `CHECK` over serial and keeps both PWM outputs at zero. |
| Motor test | `false` | `108` (example) | Ramps both sides up to the configured PWM, capped at `MAX_PWM`. The test runs once for 3 seconds, then the firmware stops the motors and prints `MOTOR TEST DONE`. |

## Build, upload, and open Serial Monitor

Open the project folder in VS Code with the PlatformIO IDE extension installed, then connect the Arduino Uno over USB. This project uses the `uno` environment, the `atmelavr` platform, and the Arduino framework. [PlatformIO configuration](platformio.ini)

Run these commands in the PlatformIO terminal from the project folder.

```sh
pio run -e uno
pio run -e uno -t upload
pio device monitor -e uno
```

On case-sensitive file systems, change both `#include "PID.h"` directives to `#include "pid.h"` to match the header filename. [main.cpp](src/main.cpp), [pid.cpp](src/pid.cpp), [pid.h](include/pid.h)

## Line tracking and recovery

The controller averages the position weights of the sensors that detect the line and multiplies the result by 1,000. A positive error indicates that the line is to the right of center, so the controller requests a higher PWM on the left to turn right. [Sensor readings](src/line_sensor.cpp)

| Status | Trigger and behavior |
| --- | --- |
| `TRACK` | One to four sensors detect the line. The robot steers using PID and saves the error from the current reading. |
| `HOLD` | All five sensors lose the line after tracking it. The robot uses the last saved error to search for the line for up to 1.5 seconds. |
| `STOP` | The tracking history is empty or the recovery period has expired. Both PWM outputs are zero. |
| `ALL` | All five sensors detect the line. The robot stops and clears its tracking history. It resumes tracking when one to four sensors detect the line again. |

In `HOLD`, the steering correction is `3 * KP * lastError`. If the last reading placed the line off-center, the robot steers toward that side. If the line was centered, both sides receive the same PWM. When one to four sensors detect the line again, the robot returns to `TRACK` and resets the derivative term. [Control loop](src/main.cpp)

## Reading the serial log

In line-following and sensor-check modes, the firmware logs about every 100 ms when there is room in the serial buffer.

```text
raw=11011 line=00100 e=0 L=85 R=85 TRACK
```

- `raw` gives the logic levels from `OUT1` through `OUT5`, with `1` representing `HIGH`.
- `line` uses the same order, with `1` marking each sensor that detects the line.
- `e` is the error printed as an integer. In `HOLD`, it shows the last saved error.
- `L` and `R` are the left and right PWM values after applying the startup limit.

## Tuning parameters

Adjust the PWM and timing settings in the robot configuration. [robot_config.h](include/robot_config.h)

| Constant | Default | Purpose |
| --- | --- | --- |
| `BASE_PWM` | 85 | Base PWM for straight travel. |
| `MAX_PWM` | 130 | Maximum PWM per side. |
| `START_PWM_STEP` | 14 | Amount added to the PWM limit on each update as the robot starts moving. |
| `CONTROL_PERIOD_US` | 10,000 µs | Control period of 10 ms. |
| `START_DELAY_MS` | 1,500 ms | Wait time after power-on or reset. |
| `PID_HOLD_MS` | 1,500 ms | Maximum time spent searching with the last saved error. |

The default gains are `KP = 0.040`, `KI = 0.001`, and `KD = 0.0009`. The integral contribution is limited to ±18 PWM units. The derivative term uses a low-pass filter with a 25 ms time constant. [PID gains](include/pid.h) · [PID controller](src/pid.cpp)
