# Pusher Robot

This is a two-wheel robot built for a STEM competition, and it pushes forward past a target line before backing up to a set point. The firmware runs both wheels with a closed-loop PID controller, so it keeps correcting the motors based on what it measures. Two MT6701 magnetic encoders track how far the wheels travel, which means the robot should still stop at the commanded distance even if the wheels or battery voltage change.

## Demo

https://youtube.com/shorts/03gnrq5I11s?feature=share

**CAD:** [View the robot design in Onshape](https://cad.onshape.com/documents/299f5818a612338b9a07fa4c/w/ddd003f91212fb30e6fe7471/e/41376dde1b726e0963889ca8?renderMode=0&uiState=6affbaaf4404645c096092cf) · [Additional Onshape view](https://cad.onshape.com/documents/299f5818a612338b9a07fa4c/w/ddd003f91212fb30e6fe7471/e/6adc518e2010d833cc8f7b89?renderMode=0&uiState=6b0bd2b7a46ccc5fcf5340d2)

<img width="1600" height="900" alt="image" src="https://github.com/user-attachments/assets/ac84c4da-0355-4581-b962-3195c231e845" />

<img width="615" height="526" alt="image" src="https://github.com/user-attachments/assets/060ab196-0544-45d1-abef-e5a27c505b5c" />


## 1. Run sequence

The firmware (`firmware/PID_Drive/PID_Drive.ino`) does one run each time you start it:

1. Press the start button on **GP15** or send `g` over serial.
2. The robot waits 2 s.
3. It drives forward `TARGET_CM` from the start (default **1050 cm**) using PID.
4. It brakes and waits 2 s at the target.
5. It reverses `REVERSE_CM` from where it stopped (default **200 cm**) using PID.
6. It brakes and stops.

This means the robot ends up about `TARGET_CM − REVERSE_CM` from the start, which is 850 cm by default.

In each direction, the robot cruises at `CRUISE` duty and slows to `SLOW_DUTY` for the last `SLOW_CM`, and then PID stops it on the target. A heading loop also trims the left and right motors so both wheels cover the same distance.

## 2. Development workflow

Each stage tests one part of the robot, so you know it works before the next stage depends on it.

| Stage | Sketch | What it checks |
|---|---|---|
| 1. Power check | `firmware/tests/Board_Power_Test/Board_Power_Test.ino` | The Pico 2 runs and the onboard LED works. |
| 2. Motor check | `firmware/tests/Motor_Test/Motor_Test.ino`, `firmware/tests/pico_motor_test/pico_motor_test.ino` | The motor driver responds, and both motors run and brake. |
| 3. Encoder check | `firmware/tests/Encoder_Test/Encoder_Test.ino`, `firmware/tests/pico_motor_test_encoder/pico_motor_test_encoder.ino` | Both MT6701 encoders answer on the I2C bus, and the reading changes as the wheel turns. |
| 4. Distance check | `firmware/tests/pico_motor_test_encoder_distance/pico_motor_test_encoder_distance.ino`, `firmware/distance_drive/` | The robot drives a set distance measured by the encoders. |
| 5. PID tuning | `firmware/pid/PID_Tuner/PID_Tuner.ino` | Which gains reach the target quickly without overshooting much. |
| 6. Drive run | `firmware/PID_Drive/PID_Drive.ino` | The tuned gains can drive a full forward-and-reverse run. |

See [Tuning the controller](docs/pid/Tuning.md) for the PID tuning steps.

## 3. Hardware

### 3.1 Design notes

- **Two I2C buses.** Both MT6701 encoders use the same fixed address `0x06`, so they can't share a bus. The left encoder shares I2C0 with the PCA9685 (address `0x40`), while the right encoder gets a second bus.
- **PWM motor drive.** The PCA9685 creates the PWM signals at about 1 kHz, which frees up the Pico's GPIO pins. The TB6612FNG is rated for about 1.2 A of continuous current.
- **Duty limit.** `MAX_DUTY` caps the duty cycle at the motors' rated voltage divided by the supply voltage, and the current code uses `6.0 / 7.8`.
- **Minimum duty.** The motors won't start moving until the duty cycle is high enough to beat friction (the stiction floor). `MIN_DUTY` sets this value in `PID_Drive.ino`.
- **Encoder resolution.** The MT6701 is a 14-bit sensor, so it gives 16,384 counts per revolution.

### 3.2 Pin map

| Signal | Pico 2 pin | Used by |
|---|---|---|
| I2C0 SDA (PCA9685 and left encoder) | GP20 | All firmware |
| I2C0 SCL (PCA9685 and left encoder) | GP21 | All firmware |
| Right encoder SDA | GP2 (PID code) or GP18 (encoder test code) | Check your wiring |
| Right encoder SCL | GP3 (PID code) or GP19 (encoder test code) | Check your wiring |
| Start button | GP15 | All firmware |
| Onboard LED | `LED_BUILTIN` | `PID_Drive.ino` status codes |

PCA9685 channel map (Waveshare board):

| Motor | PWM | IN1 | IN2 |
|---|---|---|---|
| Motor 1 (output C) | 6 | 7 | 8 |
| Motor 2 (output D) | 9 | 10 | 11 |

The PCA9685 uses I2C address `0x40`. The MT6701 encoders use I2C address `0x06`.

### 3.3 Power and wiring rules

- Power the MT6701 encoders from **3.3 V**, not 5 V.
- The Pico 2 GPIO pins **can't handle 5 V**, so only use 3.3 V logic.
- Never connect the motor supply to a Pico GPIO pin.
- Connect the supply, driver, and Pico grounds together.
- Add a current limit or fuse to the motor supply since a stalled Pololu #998 can pull about 1.6 A at 6 V.

## 4. Safety

- Do the first test with the wheels off the ground, and have a quick way to cut motor power.
- The motors stay in active brake after a run on purpose, so remove power once both have stopped.
- The run aborts if a wheel moves backward more than `BACKWARD_ABORT_MM`. If that happens, check `ENC_SIGN_L`, `ENC_SIGN_R`, and `LEFT_MOTOR_IS_M1`.
