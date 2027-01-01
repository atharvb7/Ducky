# Electronics check list

What can go wrong, what the program already handles, and what has to be checked by hand during assembly.

## Handled by the program (tested on the real ESP32, 2026-12-27)

| Problem | What happens now |
|---|---|
| Display or tilt sensor wire loose, dead or crackling | No crash, servos keep running, the part comes back by itself within about a second |
| Tilt sensor loses power for a moment | Noticed and set up again; its saved level is kept |
| Program freezes | The ESP32 restarts after 5 s and `status` says `PROGRAM HUNG` |
| Voltage drops too low | It restarts and `status` says `VOLTAGE DROPPED` |
| Voice kit or motion sensor unplugged | Ignored; random noise does nothing |
| Nonsense typed or sent over USB | Ignored; servo angles are limited to 0-180 |
| Drawing the eyes, or many servo moves at once | Never delays a step: 20 ms each, tilt sensor read in 0.4 ms |

Type `status` in the serial monitor at any time. Healthy: `imu=ok (lost 0 times) display=ok bus errors=0 slowest step=20 ms`.
If "lost" or "bus errors" goes up while you wiggle a cable, that cable is the bad one.

To repeat the tests: build with `--build-property compiler.cpp.extra_flags=-DDUCK_FAULTS` and use `fault 1..4 <seconds>` (data wire dead,
clock wire dead, both dead, crackling), `mpusleep`, `hang`, `timeit`, `vc <hex>`. Never put that build into the robot.

## To check by hand, in this order

**Before the first power-on, everything unplugged**
1. Meter on continuity: **no beep** between 6 V and GND, 5 V and GND, 3V3 and GND.
2. **Beep** between all grounds: ESP32, converter OUT-, servos, sensors, voice kit.
3. No 6 V wire touches an ESP32 pin. Nothing on CLK, CMD, SD0-SD3.
4. All I2C and power wires soldered, not plugged; a loose loop at every joint; zip ties near both ends.

**Power**
5. Converter alone: 6.0 V at OUT, before any servo is connected.
6. Capacitor 470-1000 uF, 10 V or more, across the servo 6 V and GND. **Stripe side to GND.**
7. Servo power goes over thick wire, never through the ESP32 or a breadboard.
8. Add servos one by one and look at the voltage each time. Below 5.5 V: stop and find out why.

**Servos**
9. Set every servo to its middle (90) *before* its horn goes on. Note which number moves which joint.
10. Move each joint slowly by hand through its whole range with the power off: nothing rubs, no cable gets tight.
11. First power-on of the legs: duck hanging in the air, hand on the plug.

**Reading the servo angles (multiplexer)**
12. **Measure the voltage at the potentiometer of each servo before connecting it.** It must stay below 3.3 V over the whole range.
    If it is higher, it needs two resistors, or it destroys the multiplexer and the ESP32's input.
13. Multiplexer VCC on 3V3, never 5 V or 6 V.

**Sensors**
14. GPIO 34 and 35 have no built-in pull resistor: 10 kOhm from GPIO 34 to 3V3 (voice kit) and from GPIO 35 to GND (motion sensor).
    Without them an unplugged wire sends random signals.
15. With the duck standing on a flat floor, type `level` once. It is saved.
16. Tilt it forward, back, left, right and look at `imu`: signs must match the simulation before the walk is switched on.

**Battery (later)**
17. LiPo: low-voltage alarm on, fuse in the plus wire, balance charger only, never charge it inside the duck or alone.

## Known limits
- The program can't fix a bad wire. If the tilt sensor drops out for more than a moment while walking, the duck will fall.
- Head demo (`head/`): when the ESP32 restarts, the servos go straight to the middle. Keep hands clear when plugging in. Full robot (`duck/`): all servos stay off until told.
- The walk, kick and dance are not in either program yet.
