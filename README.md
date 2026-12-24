# Balancing robot program

One ESP32 program for both motor versions. It compiles for the "ESP32 Dev Module" on Espressif's Arduino package 3.3.13 and 4.0.0, and it balances in a simplified simulation. It has **not** run on a real robot yet, so expect to tune it.

## What is in the folder

| File | What it does |
| --- | --- |
| `balancing_robot/config.h` | Motor version, pins and battery limits. The only file you need to edit. |
| `balancing_robot/balancing_robot.ino` | Reads the sensor, encoders and battery, drives the motors, handles commands. |
| `balancing_robot/balance_core.h` | The balancing maths and safety stops. |
| `simulation/simulate.cpp` | Runs that same balancing file against a simulated robot. Optional. |

## Upload

1. In the Arduino IDE, open Boards Manager and install **esp32 by Espressif Systems**. No other library is needed.
2. Open `balancing_robot.ino` and keep the three files in their `balancing_robot` folder.
3. In `config.h`, set `MOTOR_VERSION` to `KIT_MOTORS` (already chosen) or `ENCODER_MOTORS`.
4. **Turn the battery switch off.** The motor pins float while the ESP32 is being programmed, so the wheels could jump.
5. Choose the board **ESP32 Dev Module** and your USB port, then upload.
6. Open the Serial Monitor at **115200 baud** with line ending **Newline**, and type `help`.

**Testing with USB and battery together:** first unplug the wire from the 5 V supply to the ESP32's VIN pin. USB then powers the ESP32 and the battery powers the motors. Keep all grounds joined. Put the VIN wire back to run without the cable.

If the battery divider on pin 35 is not fitted yet, set `BATTERY_SENSE_FITTED` to 0. The robot then cannot protect the battery from running too low.

## First run, wheels off the ground

Pick one side of the robot as the front and keep to it. Pressing Enter on an empty line, or the BOOT button, stops the motors. Settings save themselves.

1. **Sensor.** Keep the robot still for 2 seconds after power-up. Type `status`, lean the robot forward, and type `status` again. The tilt should go up.
   - It goes down: type `flip tilt`.
   - It hardly changes: type `front y`, then check again.
2. **Motors.** Type `test left 2`, then `test right 2`. Each wheel should turn as if rolling forward. If not, type `flip left` or `flip right`.
3. **Encoders, encoder version only.** After a forward test, `status` should show that wheel's count going up. If it goes down, type `flip leftenc` or `flip rightenc`.
4. **Friction.** Try `test left 0.3`, `0.5`, `0.7` and so on, and note where the wheel first turns. Set a bit less than that, for example `set deadband 0.4`.
5. **Balance point.** Hold the robot where it feels weightless between falling forward and back, wait 3 seconds, and type `trim`.

Do not go on until steps 1 and 2 are right. A wrong direction makes the robot drive itself over.

## First balance

Put it on the floor, hold the top loosely, and type `start`. It begins after 1 second upright and still.

| What you see | Try |
| --- | --- |
| Falls slowly, wheels too weak | Raise `kp` by 0.2 |
| Rocks back and forth quickly, or buzzes | Lower `kp` by 0.2, or lower `kd` by 0.01 |
| Swings slowly, wider each time | Raise `kd` by 0.01 |
| Rolls away in one direction | Do `trim` again, then raise `kv` by 2 |
| Encoder version returns to its spot too hard | Lower `kx` by 3 |

Change one number at a time, for example `set kp 1.7`. Once it is reliable, `auto on` makes it start by itself whenever you hold it upright, so it no longer needs the cable.

## When it stops itself

- It leans more than 25° (kit motors) or 40° (encoder motors).
- It runs at full power for half a second, which also catches being picked up.
- The tilt sensor stops answering.
- The battery stays below 9.6 V for a second. It won't start below 10.2 V.
- Encoder version: a wheel is powered but not turning for 0.3 seconds.

The kit version has no wheel sensors, so it **cannot notice a stuck wheel at less than full power**. Stop it yourself if a wheel jams.

The light on pin 2 stays on while balancing, blinks slowly when ready, and blinks fast after a safety stop.
