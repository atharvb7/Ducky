// Ducky, the whole robot: 13 servos on the ESP32's own pins.  So far: servo control, safety rules, setup commands, tilt switch-off.
// The eyes, voice, angle wires and the walk come in the next steps; until then ../head/ stays the program for the head demo.
// Board: ESP32 Dev Module.  Pins and rules: body.h.  How to use it: ../SETUP_GUIDE.md.  Serial monitor at 115200, type help.
#include <Arduino.h>
#include <Preferences.h>
#include "esp_system.h"
#include "softbus.h"
#include "duckservo.h"
#include "body.h"

SoftBus bus; Body body; DuckServo servo[NJ]; Preferences prefs;
bool servosOk = true;

// ---------- tilt sensor (MPU6050 on 21, 22) ----------
const uint8_t MPU = 0x68;
bool imuOk = false, leveled = false; float acc[3] = {0, 0, 1}, up[3] = {0, 0, 1}, tiltDeg = 0; uint32_t imuLost = 0;

bool mpuSetup() { return bus.write(MPU, 0x6B, 0) && bus.write(MPU, 0x1C, 0) && bus.write(MPU, 0x1B, 0) && bus.write(MPU, 0x1A, 3); }
void imuTick(uint32_t now) {
  static uint8_t last[6]; static int same = 0, bad = 0; static uint32_t next = 0; uint8_t b[6];
  if (!imuOk) { if (now < next) return; next = now + 250; if (!bus.here(MPU) || !mpuSetup()) return; imuOk = true; same = bad = 0; Serial.println("[tilt] sensor found"); return; }
  bool ok = bus.read(MPU, 0x3B, b, 6);
  if (ok) {                                                // after a power dip it sleeps: it repeats itself or sends zeros
    same = memcmp(b, last, 6) ? 0 : same + 1; memcpy(last, b, 6);
    if (same >= 10 || !(b[0] | b[1] | b[2] | b[3] | b[4] | b[5])) { same = 0; ok = false; mpuSetup(); }
  }
  if (!ok) { if (++bad >= 10) { imuOk = false; imuLost++; Serial.println("[tilt] sensor lost: check SDA 21, SCL 22, 3V3, GND"); } return; }
  bad = 0; float n = 0, d = 0;
  for (int i = 0; i < 3; i++) { acc[i] += ((int16_t)(b[2 * i] << 8 | b[2 * i + 1]) / 16384.0f - acc[i]) * 0.2f; n += acc[i] * acc[i]; d += acc[i] * up[i]; }
  if (n < 0.04f) return;                                   // falling or nonsense: no direction
  tiltDeg = acosf(constrain(d / sqrtf(n), -1.0f, 1.0f)) * 57.3f;
  if (leveled) body.tilt(tiltDeg, now);
}
void level() {
  if (!imuOk) { Serial.println("[tilt] no sensor"); return; }
  float n = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  if (n < 0.8f || n > 1.2f) { Serial.println("[tilt] hold still and try again"); return; }
  for (int i = 0; i < 3; i++) up[i] = acc[i] / n;
  leveled = prefs.putBytes("up", up, sizeof up) == sizeof up;
  Serial.println(leveled ? "[tilt] level saved: from now on the servos switch off at 50 degrees of tilt" : "[tilt] could not save");
}

// ---------- start ----------
const char *startedBy() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power on"; case ESP_RST_BROWNOUT: return "VOLTAGE DROPPED"; case ESP_RST_PANIC: return "PROGRAM CRASHED";
    case ESP_RST_TASK_WDT: case ESP_RST_INT_WDT: case ESP_RST_WDT: return "PROGRAM HUNG"; case ESP_RST_SW: return "restart"; default: return "other";
  }
}
uint32_t slowest = 0;

void setup() {
  for (const JointDef &j : JOINT) { digitalWrite(j.pin, LOW); pinMode(j.pin, OUTPUT); digitalWrite(j.pin, LOW); }      // first of all: quiet pins
  Serial.begin(115200);
  prefs.begin("duck-body", false);
  for (int i = 0; i < NJ; i++) if (!servo[i].attach(JOINT[i].pin, i)) { servosOk = false; Serial.printf("[servo] pin %d could not start\n", JOINT[i].pin); }
  body.say = [](const char *s) { Serial.println(s); };
  body.store = [](const BodyCal &c) { return prefs.putBytes("cal", &c, sizeof c) == sizeof c; };
  BodyCal c; bool have = prefs.getBytesLength("cal") == sizeof c && prefs.getBytes("cal", &c, sizeof c) == sizeof c;
  bool good = body.begin(have ? &c : nullptr, millis());
  leveled = prefs.getBytesLength("up") == sizeof up && prefs.getBytes("up", up, sizeof up) == sizeof up;
  bus.begin(21, 22);
  Serial.printf("\n[start] because of: %s.  ALL SERVOS ARE OFF\n", startedBy());
  Serial.println(good ? "[start] saved joint settings loaded" : have ? "[start] the saved joint settings are damaged: all joints count as loose" : "[start] no joint settings yet: all joints count as loose");
  enableLoopWDT();                                         // a frozen program restarts, and then all servos are off
  Serial.println("Ducky body ready.  Type help");
}

#ifdef DUCK_TEST
#include "driver/gpio.h"
void pulses() {                                            // measure what really comes out of the 13 pins (bare board only)
  disableLoopWDT();
  for (int i = 0; i < NJ; i++) { gpio_input_enable((gpio_num_t)JOINT[i].pin); Serial.printf("[pulse] %s pin %d: %lu us, wanted %s\n", JOINT[i].name, JOINT[i].pin, pulseIn(JOINT[i].pin, HIGH, 50000), body.on[i] ? String(500 + body.servo(i) * 1900 / 180, 0).c_str() : "0"); }
  enableLoopWDT();
}
#endif

void line(const char *s) {
  if (!strcmp(s, "level")) { body.lastCmd = millis(); level(); return; }
#ifdef DUCK_TEST
  if (!strcmp(s, "pulse")) { body.lastCmd = millis(); pulses(); return; }
  if (!strcmp(s, "hang")) for (;;) {}
#endif
  if (!strcmp(s, "status")) {
    body.lastCmd = millis(); char t[40] = "no sensor"; if (imuOk) snprintf(t, sizeof t, "%.0f degrees%s", tiltDeg, leveled ? "" : " (type level once)");
    Serial.printf("[status] servos on: %d  supply: %s  tilt: %s (lost %lu times)  last switch-off: %s  last start: %s  slowest step: %lu ms  up %lu s%s\n",
                  body.count(), body.strong ? "big" : "small", t, (unsigned long)imuLost, body.why, startedBy(), (unsigned long)slowest, millis() / 1000, servosOk ? "" : "  A SERVO PIN DID NOT START");
    slowest = 0; return;
  }
  if (!body.command(s, millis())) Serial.println("I don't know that.  Type help, or press Enter to stop everything");
}

void apply() { for (int i = 0; i < NJ; i++) { if (body.on[i]) servo[i].write(body.servo(i)); else servo[i].off(); servo[i].flush(); } }

void loop() {
  static char in[80]; static int n = 0; static bool tooLong = false; static uint32_t last = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '!') { body.command("!", millis()); n = 0; tooLong = false; apply(); }                  // at once, without Enter
    else if (c == '\n') { in[n] = 0; if (tooLong) Serial.println("that line was too long"); else line(in); n = 0; tooLong = false; }
    else if (c != '\r') { if (n < (int)sizeof in - 1) in[n++] = c; else tooLong = true; }
  }
  uint32_t now = millis();
  if (now - last >= 20) {
    uint32_t d = last ? now - last : 20; if (last) slowest = max(slowest, d); last = now;
    imuTick(now); body.tick(now, d * 0.001f);
  }
  apply();
}
