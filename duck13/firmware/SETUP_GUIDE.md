# Setting up Ducky's servos, one joint at a time

Program: `duck/`. It runs all 13 servos and keeps them safe. Eyes, voice, angle wires and walking are not in it yet; the head demo stays in `head/`.

**State 2027-01-01:** tested on the laptop (202 checks and a million random steps), compiled for the ESP32. **Not yet run on the real ESP32, and never with a servo.**

## Load it and talk to it

```bash
arduino-cli compile -b esp32:esp32:esp32 duck && arduino-cli upload -b esp32:esp32:esp32 -p /dev/ttyUSB0 duck
arduino-cli monitor -p /dev/ttyUSB0 -c baudrate=115200
```

## Stop

**Press Enter on an empty line, or type `!`.** All servos go limp at once. If anything looks wrong and that doesn't help: pull the servo power.
They also switch off by themselves after 60 s without a command, when Ducky tips more than 50 degrees (after `level`), and when the tilt sensor fails.

After power-on, and after every restart, **all servos are off**.

## The joints

0 degrees = leg straight, foot flat, head level and looking ahead. Left and right are the duck's own.

| No. | Name | Joint | ESP32 pin | May go (degrees) | + means |
|---|---|---|---|---|---|
| 1 | l_yaw | left hip, turning | 2 | -17 to 17 | toes turn to the duck's left |
| 2 | l_roll | left hip, sideways | 4 | -17 to 17 | foot moves to the duck's left |
| 3 | l_hip | left hip, forward/back | 13 | -45 to 28 | leg swings back |
| 4 | l_knee | left knee | 17 | -11 to 80 | knee bends, foot goes back |
| 5 | l_ankle | left ankle | 18 | -68 to 45 | toes point down |
| 6 | neck | neck | 5 | -20 to 34 | neck leans forward |
| 7 | nod | head up/down | 14 | -45 to 45 | duck looks down |
| 8 | head | head left/right | 15 | -60 to 60 | duck looks to its left |
| 9 | r_yaw | right hip, turning | 12 | -17 to 17 | toes turn to the duck's left |
| 10 | r_roll | right hip, sideways | 19 | -17 to 17 | foot moves to the duck's left |
| 11 | r_hip | right hip, forward/back | 23 | -45 to 28 | leg swings back |
| 12 | r_knee | right knee | 25 | -11 to 80 | knee bends, foot goes back |
| 13 | r_ankle | right ankle | 26 | -68 to 45 | toes point down |

## Fitting a horn (nothing but the servo, before the leg part goes on)

1. `mid l_knee`, then the same again. The servo jumps to its middle.
2. `off`
3. Put the horn on without turning the shaft, and the next part on the horn **with the joint as straight as the teeth allow**. Fit the centre screw.
4. `fitted l_knee`. From now on the program refuses `mid` for this joint, because it could break the leg.

## Checking a joint (leg in the air, hands away)

1. Put the joint straight by hand, power on.
2. `on l_knee`, then the same again. It moves to 0, so at most a small jump.
3. Not quite straight? `jog l_knee 2` or `jog l_knee -2` until it is.
4. `zero l_knee`: this is straight now. More than 10 degrees off means the horn sits one tooth wrong.
5. `jog l_knee 8` and look at the table: did it move the **+** way?
   - Yes: `ok l_knee`
   - No: `flip l_knee`, `go l_knee 0`, `jog l_knee 8`, look again, then `ok l_knee`
6. Move it slowly towards both ends: `go l_knee 20`, `go l_knee 40` ... Something touches or a cable gets tight? Go back a little and type `high l_knee` (or `low l_knee`): that is its new limit.

Before `ok` a joint can only move 15 degrees. Everything is saved, also without power. `list` shows all joints.

## All joints, hanging

- `level` once, with the body held level: switches on the tilt protection.
- `supply small` (the normal setting): one joint moves at a time. `supply big` only with 10 A or more.
- `pose straight`, and `pose home` (the walking stance: hips -29, knees 57, ankles -29).
- `hold 300`: 5 minutes without typing instead of 1.

## Good to know

- **A servo jumps when it is switched on**, if the joint isn't where the program thinks. That is why `on` must be typed twice. The angle wires end this.
- Degrees are approximate until the angle wires are read: these servos differ by several degrees over their range.
- The small servos on pins 2, 5, 12, 14, 15 may twitch while the ESP32 starts. Servo power goes on **after** the ESP32.
- If the ESP32 doesn't start with the servo on pin 12 connected, unplug that one first.
- The directions in the program are a guess from the 3D model until step 5 has been done.

## Tests

```bash
g++ -std=c++17 -Wall -Wextra -fsanitize=address,undefined -O1 test/test_body.cpp -o /tmp/test_body && /tmp/test_body
```

On the bare ESP32, **no servo connected**: build with `--build-property compiler.cpp.extra_flags=-DDUCK_TEST`, then `pulse` measures what comes out of all 13 pins
and `hang` freezes the program (it must restart with all servos off). Never put that build into the robot.
