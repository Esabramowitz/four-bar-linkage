# Four-bar linkage

Arduino Uno firmware for a motorized four-bar linkage that positions a solenoid-driven presser over three button pairs. The controller homes against a limit switch, uses a quadrature encoder for position feedback, and drives the linkage to the position selected by a digital input.

## Demo

[Download the high-resolution demo video](docs/media/four-bar-linkage.mov).

https://github.com/user-attachments/assets/f22aba71-5294-4902-ae8d-4d46f121356c

## Build and upload

From the repository root, use the PlatformIO CLI to build the default firmware, upload it to a connected Uno, and open the serial monitor at 115200 baud.

```sh
pio run -e uno
pio run -e uno -t upload
pio device monitor -e uno
```

## Firmware environments

| Environment | Purpose |
| --- | --- |
| `uno` | Default PID controller in [src/main.cpp](src/main.cpp). `TARGET_BAND1`, `TARGET_BAND2`, and `TARGET_BAND3` set the per-button tolerances for target arrival and solenoid activation. |
| `pressing_mechanism_test` | Standalone test for the pressing mechanism. |
| `motor_test_initial` | Motor direction and braking test. |
| `motor_test_pwm` | Standalone PWM motor drive test. |

[platformio.ini](platformio.ini) also defines a `linkage_test_no_pid` environment that requires a local `src/linkage_test_no_pid.cpp` file. That source is absent from the repository.

## Controller pin assignments

These Arduino Uno pin assignments apply to the `uno` environment.

| Signal | Pin |
| --- | --- |
| Quadrature encoder, channels A and B | D2, D3 |
| Home limit switch | D8 |
| Motor driver PWM enable | D11 |
| Motor driver direction inputs | D12, D13 |
| Button 1, 2, and 3 command inputs | A0, A1, A2 |
| Solenoid control output | A4 |

Positions and tolerances are in encoder counts relative to home. The target positions and PID gains are defined in `src/main.cpp`.

## Serial telemetry

The serial monitor shows the controller state, motor and target positions, gravity compensation voltage, desired motor voltage, and solenoid output state (`A4`). The [`motor_csv` monitor filter](monitor/filter_motor_csv.py) passes those lines through to the terminal. CSV logging for the current format requires a parser update.
