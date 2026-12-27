# Duck13 head demo: wiring

Before and during assembly, go through [CHECKLIST.md](CHECKLIST.md).

Stage 1 uses only the parts already on hand: ESP32, ESP32-CAM, 3× SG90, 1.3" OLED (SH1106, I2C), VC-02 voice kit, HC-SR501 motion sensor, MPU6050 (GY-521), 18650 cell.
The code is the same code the full robot will run; legs (MG996R/MG90S) plug in later.

## ESP32 (main board), firmware `head/`

| Part | Part pin | ESP32 pin |
|---|---|---|
| OLED 1.3" | VCC / GND | 3V3 / GND |
| | SDA / SCL | GPIO 21 / GPIO 22 |
| MPU6050 (GY-521) | VCC / GND | 3V3 / GND |
| | SDA / SCL | GPIO 21 / GPIO 22 (**same two wires as the OLED**) |
| | AD0, INT, XDA, XCL | leave unconnected |
| SG90 #1, **head yaw** | orange (signal) | GPIO 18 |
| SG90 #2, hip yaw left (calibration only for now) | orange | GPIO 19 |
| SG90 #3, hip yaw right (calibration only for now) | orange | GPIO 23 |
| all SG90s | red / brown | **5 V servo rail** / GND (see Power) |
| HC-SR501 motion sensor | VCC / GND | 5V (VIN) / GND (it needs 5 V; its OUT is 3.3 V, safe for the ESP32) |
| | OUT | GPIO 27 |
| VC-02 | VCC / GND | 5V (VIN) / GND |
| | pin labelled TX | GPIO 16 |
| | pin labelled RX | GPIO 17 |

All grounds are joined: ESP32, servos, sensor, VC-02, battery.

## Full robot without a servo board (38-pin ESP32), plan, not in the firmware yet

The ESP32 drives all 13 servos itself. Every usable output pin is taken.

| Pins | Used for |
|---|---|
| GPIO 4, 13, 17, 18, 19, 23, 25, 26 | the 8 big leg servos (MG996R): these pins stay quiet at start-up |
| GPIO 2, 5, 12, 14, 15 | the 5 small servos (3 SG90, 2 MG90S): these may twitch at start-up |
| GPIO 21, 22 | display and MPU6050 |
| GPIO 34 | VC-02 TX1 (the ESP32 only listens) |
| GPIO 35 | HC-SR501 |
| GPIO 16, 27, 32, 33 | multiplexer S0, S1, S2, S3 |
| GPIO 36 (VP) | multiplexer SIG: the angles of all 13 servos, one after the other |
| GPIO 39 (VN) | free, input only |

The multiplexer is a 16-channel board (V599, CD74HC4067 type). Power it from **3V3**, never 5 V or 6 V, because its SIG pin goes straight
into the ESP32. EN goes to GND. C0-C12 go to the servos' angle wires (a wire soldered to the middle pin of the potentiometer inside each servo).

- **Never use the pins marked CLK, CMD, SD0, SD1, SD2, SD3** (GPIO 6-11): they belong to the ESP32's own memory.
- GPIO 0 is the boot button's pin and must not be pulled low at start-up; leave it free. GPIO 12 must be low at start-up:
  if the board won't boot with that servo connected, check this pin first.
- The head demo above keeps its own pins until the legs are built; the small servos move then.
- Servo power never goes through the ESP32 or a breadboard.

## VC-02-Kit ("NodeMCU-Series VC-01/02-Kit")

- **VCC is a 5 V input**; the logic pins are 3.3 V. The pins marked SDA_5V and SCL_5V are 5 V: never connect them to the ESP32.
- On the desk: power it from its own micro-USB and connect only **TX1 → GPIO 16** and **GND → GND**. Then leave VCC unconnected.
- By the data sheet, TX1 is the command port at 115200 baud and IOB8 only a log output at 57600. Measured on IOB8 (2026-12-27): something
  at 57600 that is not the command code. The kit's USB carries the clean codes at 115200. TX1 confirmed 2026-12-27: wake word, "light on" and "light off" all
  arrive on GPIO 16 at 115200, 9 of 9, and move the duck.
- Factory wake word: "Hey Pudding". Codes: `5A cc 00 00 ss`, ss = sum of the first four bytes. cc 00 = wake word, 01 = stopped listening,
  27 = "turn on the light", 28 = "turn off the light".
- Own phrases are made on voice.ai-thinker.com (needs an account) and loaded over its USB with Ai-Thinker's update tool.
- **Its speaker is rectangular with two screw ears, not a round 40 mm one.** The belly cradle in the print is made for a round speaker:
  measure it and check the fit before `odm_body_middle_bottom` is printed.

## ESP32-CAM, firmware `cam/`

Runs on its own: 5 V + GND only. It streams over Wi-Fi to the laptop (Fridayy).
To flash it, use an ESP32-CAM-MB USB base or a USB-serial adapter: hold IO0 to GND, then reset.

## Power

The 18650 is a single 3.7 V cell (2600 mAh), so it needs a **5 V boost module**: MT3608, or any "18650 to 5 V 2 A" board.
- **Desk testing:** power the ESP32 from the laptop USB. One SG90 on VIN is fine.
- **Battery:** 18650 → boost (set to 5.0 V) → servo rail + ESP32 VIN + ESP32-CAM 5V. Add a 470–1000 µF capacitor across the servo rail.
- **Full robot later:** one 18650 can't run 8× MG996R; they pull over 1 A each when they stall. The walking robot needs 2× 18650 in series (2S, 7.4 V) and a 6 V / 5 A or larger buck converter for the servos. Add that to the next order.

## Flash & talk to it

```bash
arduino-cli compile -b esp32:esp32:esp32 head && arduino-cli upload -b esp32:esp32:esp32 -p /dev/ttyUSB0 head
arduino-cli monitor -p /dev/ttyUSB0 -c baudrate=115200
```

Then type `act hello`, `mood happy`, `look 40`, `imu`, `status`.

## What the motion sensors do

- **HC-SR501 (PIR):** someone walks past, and it wakes up or smiles.
  - Turn the **time** knob fully anticlockwise (shortest hold) and the **sensitivity** knob to the middle.
  - Set the jumper to **H** (repeat trigger).
  - It needs about 1 minute after power-on to settle; it may trigger randomly until then.
- **MPU6050:**
  - Boot it standing level, because it takes "level" from its position at power-on.
  - **Tilt:** its eyes slide toward the low side.
  - **Past 40° (picked up, tipped):** surprised face.
  - **Shake:** dizzy (angry face plus a head shake).
  - **Sharp tap:** wakes it.
  - Later, the same sensor gives the walking controller its sense of balance.

## Teaching it voice commands

The VC-02's commands are set in its own firmware, so the ESP32 learns the code each phrase sends:
1. Say the VC-02 wake word, then a command ("turn left", say).
2. The monitor prints `[voice] frame A5FA00... -> (unknown)`.
3. Type `learn left`. It's saved in flash.

Actions you can link a phrase to: `hello, left, right, center, sleep, wake, dance, no, happy, sad, angry, surprised`.

## Servo calibration (all 3 SG90s)

Before a servo horn or bracket goes on: `s1 90` → the servo goes to centre. Fit the horn as close to straight as possible, then note any remaining error in `TRIM[]` in `head.ino`.
