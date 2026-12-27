// Duck13 head demo: OLED eyes + SG90 head turn + motion wake + VC-02 voice + MPU6050 tilt/shake/tap.
// Board: ESP32 Dev Module.  Wiring: see ../WIRING.md
//
// Serial monitor (115200) commands:
//   mood <normal|happy|sad|angry|surprised|sleepy|sleep>
//   look <-60..60>        turn head (degrees, + = left)
//   s<0|1|2> <0..180>     raw servo angle (0 head_yaw, 1 hip_yaw_l, 2 hip_yaw_r)
//   act <action>          run an action (hello, left, right, center, sleep, wake, dance, happy, sad, angry)
//   learn <action>        link the LAST voice frame from the VC-02 to <action> (saved in flash)
//   codes / forget        list / clear learned voice codes
//   i2c                   list I2C devices found (OLED 0x3C, MPU6050 0x68)
//   imu                   print tilt (roll/pitch, degrees) and acceleration
//   lag<0|1|2>            time a servo's reaction with the MPU6050 taped to its arm (swings 75-105 degrees, no load!)
//   status

#include <Arduino.h>
#include <U8g2lib.h>
#include "duckservo.h"
#include <Preferences.h>
#include "esp_system.h"
#include "esp32-hal-periman.h"
#include "driver/gpio.h"
#include "softbus.h"

// ---------- pins ----------
const int PIN_SDA = 21, PIN_SCL = 22;          // SH1106 OLED (0x3C) + MPU6050 (0x68), same I2C bus
const int PIN_SERVO[3] = {18, 19, 23};         // head_yaw, hip_yaw_l, hip_yaw_r (SG90)
const int PIN_PIR = 27;                        // motion sensor OUT
const int PIN_VC_RX = 16, PIN_VC_TX = 17;      // VC-02 TX -> 16, VC-02 RX <- 17
const uint32_t VC_BAUD = 115200;

// ---------- head servo ----------
const float YAW_CENTER = 90, YAW_RANGE = 60;    // degrees each side
const float TRIM[3] = {0, 0, 0};               // per-servo centre trim, set during calibration

enum Mood { NORMAL, HAPPY, SAD, ANGRY, SURPRISED, SLEEPY, ASLEEP };
struct Step { uint16_t ms; float yaw; float gx; Mood m; };

SoftBus bus;
bool oledFail = false;                         // the display missed something since it was last set up

uint8_t oledByte(u8x8_t *u, uint8_t msg, uint8_t n, void *p) {     // U8g2 talks to the display through our own bus
  static bool ok, mine; static int ctrl;
  switch (msg) {
    case U8X8_MSG_BYTE_START_TRANSFER: mine = bus.takeLow(); ok = mine && bus.start() && bus.put(0x3C << 1); ctrl = -1; break;
    case U8X8_MSG_BYTE_SEND:
      for (uint8_t *b = (uint8_t *)p; n && ok; n--) {
        if (ctrl < 0) ctrl = *b;
        else if (bus.urgent && ctrl == 0x40) {                       // the tilt sensor is waiting: pause between two bytes of picture
          bus.stop(); bus.give(); mine = bus.takeLow(); ok = mine && bus.start() && bus.put(0x3C << 1) && bus.put(0x40);
          if (!ok) break;
        }
        ok = bus.put(*b++);
      }
      break;
    case U8X8_MSG_BYTE_END_TRANSFER: if (mine) { bus.stop(); bus.give(); mine = false; } if (!ok) oledFail = true; break;
  }
  return 1;
}
uint8_t oledDelay(u8x8_t *, uint8_t msg, uint8_t n, void *) { if (msg == U8X8_MSG_DELAY_MILLI) delay(n); return 1; }

class DuckOled : public U8G2 {
 public:
  DuckOled() : U8G2() { u8g2_Setup_sh1106_i2c_128x64_noname_f(&u8g2, U8G2_R0, oledByte, oledDelay); }
} oled;
DuckServo servo[3];
Preferences prefs;

const char *MOOD_NAME[] = {"normal", "happy", "sad", "angry", "surprised", "sleepy", "sleep"};

Mood mood = NORMAL;
uint32_t moodUntil = 0;           // temporary mood ends here (0 = permanent)
float gazeX = 0, gazeY = 0;       // current gaze, -1..1
float gazeTX = 0, gazeTY = 0;     // target gaze
float yaw = 0, yawT = 0;          // head angle (deg, + = left)
bool headFollow = true;           // head follows gaze when idle
uint32_t nextSaccade = 0, nextBlink = 0, blinkStart = 0;
uint32_t lastActivity = 0;
const uint32_t SLEEPY_AFTER = 90000, SLEEP_AFTER = 150000;

// ---------- actions (scripted moves) ----------
const Step *script = nullptr; int scriptLen = 0, scriptIdx = 0; uint32_t stepEnd = 0;

const Step S_HELLO[] = {{350, 25, .6, HAPPY}, {350, -25, -.6, HAPPY}, {350, 25, .6, HAPPY}, {600, 0, 0, HAPPY}};
const Step S_DANCE[] = {{250, 35, 1, HAPPY}, {250, -35, -1, HAPPY}, {250, 35, 1, HAPPY}, {250, -35, -1, HAPPY},
                        {250, 20, .5, HAPPY}, {250, -20, -.5, HAPPY}, {500, 0, 0, HAPPY}};
const Step S_NO[]    = {{200, 20, 0, ANGRY}, {200, -20, 0, ANGRY}, {200, 20, 0, ANGRY}, {400, 0, 0, ANGRY}};
const Step S_WAKE[]  = {{700, 0, 0, SURPRISED}, {500, 30, .8, NORMAL}, {500, -30, -.8, NORMAL}, {600, 0, 0, HAPPY}};

void runScript(const Step *s, int n) { script = s; scriptLen = n; scriptIdx = -1; stepEnd = 0; }

void setMood(Mood m, uint32_t forMs = 0) { mood = m; moodUntil = forMs ? millis() + forMs : 0; }

void touch() {                     // any interaction keeps it awake
  lastActivity = millis();
  if (mood == ASLEEP || mood == SLEEPY) { setMood(NORMAL); runScript(S_WAKE, 4); }
}

bool doAction(const String &a) {
  touch();
  if (a == "hello") runScript(S_HELLO, 4);
  else if (a == "dance") runScript(S_DANCE, 7);
  else if (a == "no") runScript(S_NO, 4);
  else if (a == "left")   { headFollow = false; yawT = 45;  gazeTX = 1; }
  else if (a == "right")  { headFollow = false; yawT = -45; gazeTX = -1; }
  else if (a == "center") { headFollow = true;  yawT = 0;   gazeTX = 0; }
  else if (a == "sleep")  { script = nullptr; setMood(ASLEEP); yawT = 0; lastActivity = millis() - SLEEP_AFTER; }
  else if (a == "wake")   { setMood(NORMAL); runScript(S_WAKE, 4); }
  else if (a == "happy")  setMood(HAPPY, 4000);
  else if (a == "sad")    setMood(SAD, 4000);
  else if (a == "angry")  setMood(ANGRY, 4000);
  else if (a == "surprised") setMood(SURPRISED, 2500);
  else return false;
  return true;
}

// ---------- eyes ----------
volatile bool oledOk = false;

void oledFind() {                                      // runs on the display's own core
  bool here = bus.here(0x3C);
  if (here && (!oledOk || oledFail)) {                 // new, back again, or it missed data (a power dip clears its settings)
    if (!oledOk) Serial.println("[oled] display found");
    oledFail = false; oled.begin();
  }
  if (!here && oledOk) Serial.println("[oled] display lost: check SDA 21 / SCL 22 / 3V3 / GND");
  oledOk = here;
}

void drawEyes() {
  if (!oledOk) return;
  oled.clearBuffer();
  uint32_t now = millis();
  // blink: 0 open .. 1 closed
  float b = 0;
  if (blinkStart) {
    float t = (now - blinkStart) / 160.0f;
    b = t < 1 ? t : (t < 2 ? 2 - t : 0);
    if (t >= 2) blinkStart = 0;
  }
  if (mood == ASLEEP) {
    for (int e = 0; e < 2; e++) oled.drawBox(e ? 74 : 26, 36, 28, 3);
    int z = (now / 600) % 3;
    oled.setFont(u8g2_font_6x10_tf);
    for (int i = 0; i <= z; i++) oled.drawStr(100 + i * 7, 22 - i * 7, "z");
    oled.sendBuffer();
    return;
  }
  int w = 28, h = 34;
  if (mood == SURPRISED) { w = 32; h = 40; }
  if (mood == SLEEPY) b = max(b, 0.55f);
  int hh = max(3, (int)(h * (1 - b)));
  int ox = (int)(gazeX * 12), oy = (int)(gazeY * 6);
  for (int e = 0; e < 2; e++) {
    int cx = (e ? 88 : 40) + ox, cy = 32 + oy;
    int x = cx - w / 2, y = cy - hh / 2;
    oled.setDrawColor(1);
    if (mood == SURPRISED && hh > 10) oled.drawDisc(cx, cy, min(w, hh) / 2);
    else oled.drawRBox(x, y, w, hh, min(8, hh / 2 - 1 > 0 ? hh / 2 - 1 : 1));
    oled.setDrawColor(0);
    if (mood == HAPPY && hh > 10) oled.drawRBox(x - 2, cy + 2, w + 4, h, 8);             // smiling eyes: cut bottom
    if (mood == SAD) {                                                                    // outer corners droop
      if (e) oled.drawTriangle(x + w + 1, y - 1, x + w + 1, y + 14, x + 6, y - 1);
      else   oled.drawTriangle(x - 1, y - 1, x - 1, y + 14, x + w - 6, y - 1);
    }
    if (mood == ANGRY) {                                                                  // inner corners down
      if (e) oled.drawTriangle(x - 1, y - 1, x - 1, y + 14, x + w + 1, y - 1);
      else   oled.drawTriangle(x + w + 1, y - 1, x + w + 1, y + 14, x - 1, y - 1);
    }
    oled.setDrawColor(1);
  }
  oled.sendBuffer();
}

void oledTask(void *) {                                // the eyes run on core 0, so drawing never delays balance and servos
  uint32_t find = 0;
  for (;;) { if (millis() - find > 1000 || oledFail) { find = millis(); oledFind(); } drawEyes(); delay(oledOk ? 30 : 200); }
}

// ---------- MPU6050 (GY-521): tilt, shake, tap ----------
const uint8_t MPU = 0x68;                      // AD0 low (GY-521 default); 0x69 if AD0 is tied high
bool imuOk = false;
float ax = 0, ay = 0, az = 1, roll = 0, pitch = 0, shakeE = 0;   // g, degrees
float roll0 = 0, pitch0 = 0;                   // mounting offset, taken at boot (stand it level)
uint32_t imuEventUntil = 0;

uint32_t imuLost = 0;                          // how often it dropped out since start-up
bool mpuWrite(uint8_t reg, uint8_t v) { return bus.write(MPU, reg, v); }
bool mpuSetup() { return mpuWrite(0x6B, 0x00) && mpuWrite(0x1C, 0x00) && mpuWrite(0x1B, 0x00) && mpuWrite(0x1A, 0x03); }

bool mpuRead() {
  static uint8_t last[6]; static int same = 0, bad = 0; uint8_t b[6];
  bool ok = bus.read(MPU, 0x3B, b, 6);
  if (ok) {                                    // a power dip puts it to sleep: then it repeats itself or sends zeros
    same = memcmp(b, last, 6) == 0 ? same + 1 : 0; memcpy(last, b, 6);
    if (same >= 10 || !(b[0] | b[1] | b[2] | b[3] | b[4] | b[5])) { same = 0; ok = false; mpuSetup(); }
  }
  if (!ok) {
    if (++bad == 10) { imuOk = false; imuLost++; bad = 0; Serial.println("[imu] MPU6050 lost: check SDA 21 / SCL 22 / 3V3 / GND"); }
    return false;                              // keep the last good values
  }
  bad = 0;
  const float k = 1.0f / 16384.0f;             // +-2 g range
  float n[3]; for (int i = 0; i < 3; i++) n[i] = (int16_t)(b[2 * i] << 8 | b[2 * i + 1]) * k;
  float dyn = fabsf(sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]) - 1.0f);      // jerk away from plain gravity
  shakeE = shakeE * 0.9f + dyn;                // decaying "shake energy"
  static uint32_t nextTap = 0;
  if (dyn > 0.9f) {                            // a crackling wire can fake one reading, not two in a row
    uint8_t c[6]; if (!bus.read(MPU, 0x3B, c, 6)) return false;
    float d = 0; for (int i = 0; i < 3; i++) { float v = (int16_t)(c[2 * i] << 8 | c[2 * i + 1]) * k; d += v * v; }
    if (fabsf(sqrtf(d) - 1.0f) < 0.45f) { shakeE -= dyn; return false; }
  }
  if (dyn > 0.9f && millis() > nextTap) { nextTap = millis() + 500; Serial.println("[imu] tap"); touch(); }
  ax += (n[0] - ax) * 0.2f; ay += (n[1] - ay) * 0.2f; az += (n[2] - az) * 0.2f;
  roll = atan2f(ay, az) * 57.3f - roll0;
  pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.3f - pitch0;
  return true;
}

void imuLevel(bool save) {                     // measure which way is level; do it with the duck standing on a flat floor
  float r = 0, p = 0; int n = 0; roll0 = pitch0 = 0;
  for (int i = 0; i < 60; i++) { if (mpuRead() && i >= 40) { r += roll; p += pitch; n++; } delay(5); }
  if (n) { roll0 = r / n; pitch0 = p / n; }
  if (save && n) { prefs.putFloat("roll0", roll0); prefs.putFloat("pitch0", pitch0); prefs.putBool("level", true); }
  shakeE = 0;
}

void imuBegin() {                              // at start-up, and whenever it comes back
  static bool first = true;
  if (!mpuSetup()) return;
  delay(5); imuOk = true;
  if (first) {
    first = false;
    if (prefs.getBool("level", false)) { roll0 = prefs.getFloat("roll0", 0); pitch0 = prefs.getFloat("pitch0", 0); }
    else imuLevel(false);
  }
  Serial.printf("[imu] MPU6050 ok, level offset roll %.1f pitch %.1f%s\n", roll0, pitch0, prefs.getBool("level", false) ? " (saved)" : "");
}

void imuReact(uint32_t now) {
  if (!imuOk || !mpuRead()) return;
  if (now < imuEventUntil) return;
  if (shakeE > 6.0f) {                          // shaken: dizzy
    Serial.println("[imu] shake"); touch(); runScript(S_NO, 4); shakeE = 0; imuEventUntil = now + 2500;
  } else if (fabsf(roll) > 40 || fabsf(pitch) > 40) {   // tipped over / picked up sideways
    Serial.printf("[imu] tilted roll %.0f pitch %.0f\n", roll, pitch);
    touch(); script = nullptr; setMood(SURPRISED, 2000); imuEventUntil = now + 2000;
  } else if (!script && mood != ASLEEP && (fabsf(roll) > 12 || fabsf(pitch) > 12)) {
    gazeTX = constrain(-roll / 35.0f, -1.0f, 1.0f);    // eyes slide toward the low side
    gazeTY = constrain(pitch / 35.0f, -1.0f, 1.0f);
    nextSaccade = now + 600;
  }
}

// how long after a command does the servo's arm start to move, and how fast does it get?  MPU6050 taped to the arm.
float gyroMag() {
  uint8_t b[6]; if (!bus.read(MPU, 0x43, b, 6)) return -1;
  float g[3]; for (int i = 0; i < 3; i++) g[i] = (int16_t)(b[2 * i] << 8 | b[2 * i + 1]) / 16.4f;
  return sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
}

void lagTest(int i) {
  if (!imuOk) { Serial.println("[lag] MPU6050 not found"); return; }
  mpuWrite(0x1A, 0x00); mpuWrite(0x1B, 0x18);          // fastest filter, +-2000 deg/s
  Serial.println("[lag] move,start_ms,t90_ms,peak_deg_s,travel_deg");
  disableLoopWDT(); servo[i].write(75); delay(1500);
  for (int k = 0; k < 12; k++) {
    int to = k % 2 ? 75 : 105; delay(900 + random(0, 21));                      // random moment in the 20 ms pulse cycle
    float base = 0; for (int j = 0; j < 100; j++) { base += gyroMag() / 100; delay(1); }
    static float w[600]; static uint16_t t[600]; int n = 0; uint32_t t0 = micros(); servo[i].write(to);
    while (micros() - t0 < 500000 && n < 600) { float g = gyroMag(); w[n] = g < 0 ? 0 : max(0.0f, g - base); t[n++] = (micros() - t0) / 100; }
    float peak = 0, ang = 0; int st = -1; for (int j = 0; j < n; j++) peak = max(peak, w[j]);
    for (int j = 2; j < n && st < 0; j++) if (w[j] > 25 && w[j - 1] > 25 && w[j - 2] > 25) st = j - 2;
    for (int j = 1; j < n; j++) ang += w[j] * (t[j] - t[j - 1]) * 1e-4f;
    float a = 0, t90 = -1; for (int j = 1; j < n && t90 < 0; j++) { a += w[j] * (t[j] - t[j - 1]) * 1e-4f; if (a > 0.9f * ang) t90 = t[j] * 0.1f; }
    Serial.printf("[lag] %d->%d,%.1f,%.1f,%.0f,%.1f\n", 180 - to, to, st < 0 ? -1.0f : t[st] * 0.1f, t90, peak, ang);
  }
  servo[i].write(90); mpuWrite(0x1A, 0x03); mpuWrite(0x1B, 0x00); shakeE = 0;
  enableLoopWDT(); Serial.println("[lag] done");
}

void i2cScan() {
  String found;
  for (uint8_t a = 1; a < 127; a++) {
    if (bus.here(a)) {
      char t[24]; snprintf(t, sizeof t, " 0x%02X%s", a, a == 0x3C || a == 0x3D ? "(OLED)" : (a == 0x68 || a == 0x69) ? "(MPU6050)" : "");
      found += t;
    }
  }
  Serial.println(found.length() ? "[i2c] found:" + found : "[i2c] nothing on SDA 21 / SCL 22: check wiring and 3V3");
}

// ---------- VC-02 voice frames ----------
uint8_t vcBuf[16]; int vcLen = 0; uint32_t vcLast = 0;
String lastFrame;                                      // hex of last complete frame

String hexOf(const uint8_t *b, int n) {
  String s; char t[4];
  for (int i = 0; i < n; i++) { sprintf(t, "%02X", b[i]); s += t; }
  return s;
}

String voiceKey(const String &hex) {                    // flash keys hold 15 letters; longer codes get a checksum as their name
  if (hex.length() <= 15) return hex;
  uint32_t h = 2166136261u; for (char c : hex) h = (h ^ (uint8_t)c) * 16777619u;
  char t[12]; snprintf(t, sizeof t, "h%08lX", (unsigned long)h); return t;
}

void onVoiceFrame(const uint8_t *b, int n) {
  bool junk = n < 2;                                   // line noise (VC-02 unplugged / booting): 1 byte, all FF or 00
  for (int i = 0; i < n && !junk; i++) if (b[i] != 0xFF && b[i] != 0x00) break; else if (i == n - 1) junk = true;
  if (junk) return;
  // VC-02 factory program (measured 2026-12-27, on its USB): 5A <command> 00 00 <sum of the four>
  if (n == 5 && b[0] == 0x5A) {
    if ((uint8_t)(b[0] + b[1] + b[2] + b[3]) != b[4]) { Serial.println("[voice] damaged code ignored"); return; }
    if (b[1] == 0x00) { Serial.println("[voice] wake word"); touch(); if (!script) setMood(SURPRISED, 1200); gazeTX = gazeTY = 0; nextSaccade = millis() + 4000; return; }
    if (b[1] == 0x01) return;                          // it stopped listening
  }
  String hex = hexOf(b, n);
  lastFrame = hex;
  String act = prefs.getString(voiceKey(hex).c_str(), "");
  if (!act.length() && n == 5 && b[0] == 0x5A) act = b[1] == 0x27 ? "hello" : b[1] == 0x28 ? "sleep" : "";   // factory "turn on / off the light", until our own commands are loaded
  Serial.printf("[voice] frame %s -> %s\n", hex.c_str(), act.length() ? act.c_str() : "(unknown: type 'learn <action>')");
  if (act.length()) doAction(act);                     // unknown codes do nothing: a loose wire can send any
}

void pollVoice() {
  while (Serial2.available()) {
    if (vcLen < (int)sizeof(vcBuf)) vcBuf[vcLen++] = Serial2.read(); else Serial2.read();
    vcLast = millis();
  }
  if (vcLen && millis() - vcLast > 30) { onVoiceFrame(vcBuf, vcLen); vcLen = 0; }   // 30 ms gap ends a frame
}

#ifdef DUCK_FAULTS
// ---------- loose wires on purpose (test build only) ----------
// The ESP32 pulls its own data wires down while the I2C hardware keeps running: the same as a bad contact or a dead module.
#include "esp_rom_gpio.h"
#include "soc/gpio_sig_map.h"
#include "driver/gpio.h"
volatile uint32_t faultEnd = 0; volatile int faultKind = 0;
void wireHold(int pin, bool low) {
  // pull the wire down through a spare signal (constant 0), whatever the bus code writes to the pin
  esp_rom_gpio_connect_out_signal(pin, low ? 224 : SIG_GPIO_OUT_IDX, false, false);        // 224..228 pass their input through: nothing connected = 0
}
void faultTask(void *) {                               // 1 SDA dead, 2 SCL dead, 3 both dead, 4 crackling contact
  for (;;) {
    if (faultKind) {
      int k = faultKind;
      if (k == 4) { int p = random(2) ? PIN_SDA : PIN_SCL; wireHold(p, true); delayMicroseconds(random(1, 400)); wireHold(p, false); delayMicroseconds(random(20, 3000)); if (random(200) == 0) delay(1); }
      else { if (k & 1) wireHold(PIN_SDA, true); if (k & 2) wireHold(PIN_SCL, true); delay(5); }
      if (millis() > faultEnd) { faultKind = 0; wireHold(PIN_SDA, false); wireHold(PIN_SCL, false); Serial.println("[fault] over"); }
    } else delay(10);
  }
}
#endif

// ---------- serial console ----------
void listCodes() {
  String keys = prefs.getString("_keys", "");
  Serial.println(keys.length() ? "[codes] " + keys : "[codes] none learned yet");
}

uint32_t slowest = 0;                                  // longest gap between two 20 ms steps since the last status

const char *startedBy() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power on"; case ESP_RST_BROWNOUT: return "VOLTAGE DROPPED"; case ESP_RST_PANIC: return "PROGRAM CRASHED";
    case ESP_RST_TASK_WDT: case ESP_RST_INT_WDT: case ESP_RST_WDT: return "PROGRAM HUNG"; case ESP_RST_SW: return "restart"; default: return "other";
  }
}

void handleLine(String l) {
  l.trim();
  int sp = l.indexOf(' ');
  String cmd = sp < 0 ? l : l.substring(0, sp), arg = sp < 0 ? "" : l.substring(sp + 1);
#ifdef DUCK_FAULTS
  if (cmd == "fault") { faultEnd = millis() + 1000 * max(1, (int)arg.substring(2).toInt()); faultKind = arg[0] - '0'; Serial.printf("[fault] kind %d\n", faultKind); return; }
  if (cmd == "timeit") {
    uint32_t t, a = 0, am = 0, b = 0, bm = 0, c = 0, cm = 0; uint8_t d[6];
    for (int i = 0; i < 100; i++) {
      t = micros(); bus.read(MPU, 0x3B, d, 6); t = micros() - t; a += t; am = max(am, t);
      t = micros(); servo[1].write(90 + (i & 1)); t = micros() - t; b += t; bm = max(bm, t);
      t = micros(); servo[1].write(90 + (i & 1)); servo[2].write(90 + (i & 1)); t = micros() - t; c += t; cm = max(cm, t); delay(3);
    }
    Serial.printf("[time] tilt sensor %lu us (max %lu)  one servo %lu us (max %lu)  two servos %lu us (max %lu)\n", a / 100, am, b / 100, bm, c / 100, cm); return;
  }
  if (cmd == "hang") { Serial.println("[fault] program frozen"); for (;;) {} }
  if (cmd == "vc") { uint8_t b[16]; int n = min(16, (int)arg.length() / 2); for (int i = 0; i < n; i++) b[i] = strtol(arg.substring(2 * i, 2 * i + 2).c_str(), nullptr, 16); onVoiceFrame(b, n); return; }
  if (cmd == "mpusleep") { mpuWrite(0x6B, 0x40); Serial.println("[fault] MPU6050 asleep, as after a power dip"); return; }
#endif
  if (cmd == "mood") {
    for (int i = 0; i <= ASLEEP; i++) if (arg == MOOD_NAME[i]) { touch(); setMood((Mood)i); }
  } else if (cmd == "look") {
    touch(); headFollow = false; yawT = constrain(arg.toFloat(), -YAW_RANGE, YAW_RANGE); gazeTX = yawT / YAW_RANGE;
  } else if (cmd.length() == 2 && cmd[0] == 's' && isDigit(cmd[1])) {
    int i = cmd[1] - '0';
    if (i >= 0 && i < 3) { if (i == 0) { headFollow = false; yawT = YAW_CENTER - constrain(arg.toFloat(), 0, 180); }
                           else { servo[i].write(constrain(arg.toFloat(), 0, 180) + TRIM[i]); Serial.printf("[servo] s%d -> %d\n", i, (int)constrain(arg.toInt(), 0, 180)); } }
  } else if (cmd.length() == 4 && cmd.startsWith("lag") && cmd[3] >= '0' && cmd[3] <= '2') {
    lagTest(cmd[3] - '0');
  } else if (cmd == "act") {
    if (!doAction(arg)) Serial.println("unknown action");
  } else if (cmd == "learn") {
    if (!lastFrame.length()) { Serial.println("say a command to the VC-02 first"); return; }
    if (!arg.length()) { Serial.println("learn what? e.g. learn dance"); return; }
    if (!prefs.putString(voiceKey(lastFrame).c_str(), arg)) { Serial.println("[learn] could not save"); return; }
    String keys = prefs.getString("_keys", "");
    if (keys.indexOf(lastFrame) < 0) prefs.putString("_keys", keys + lastFrame + "=" + arg + " ");
    Serial.printf("[learn] %s -> %s\n", lastFrame.c_str(), arg.c_str());
  } else if (cmd == "codes") listCodes();
  else if (cmd == "forget") {
    float a = roll0, b = pitch0; bool lv = prefs.getBool("level", false); prefs.clear();
    if (lv) { prefs.putFloat("roll0", a); prefs.putFloat("pitch0", b); prefs.putBool("level", true); }
    Serial.println("[codes] cleared");
  }
  else if (cmd == "level") {
    if (imuOk) { imuLevel(true); Serial.printf("[imu] level saved: roll %.1f pitch %.1f\n", roll0, pitch0); } else Serial.println("[imu] not connected");
  }
  else if (cmd == "i2c") i2cScan();
  else if (cmd == "imu") {
    if (imuOk) Serial.printf("[imu] roll %.1f pitch %.1f  a=(%.2f %.2f %.2f) g  shake %.1f\n", roll, pitch, ax, ay, az, shakeE);
    else Serial.println("[imu] not connected");
  }
  else if (cmd == "status") Serial.printf("mood=%s yaw=%.1f pir=%d imu=%s (lost %lu times) display=%s bus errors=%lu slowest step=%lu ms last start: %s up %lus\n",
      MOOD_NAME[mood], yaw, digitalRead(PIN_PIR), imuOk ? "ok" : "none", (unsigned long)imuLost, oledOk ? "ok" : "none", (unsigned long)bus.fails,
      (unsigned long)slowest, startedBy(), millis() / 1000), slowest = 0;
  else Serial.println("commands: mood look s0..s2 act learn codes forget level i2c imu lag0..2 status");
}

// ---------- main ----------
void setup() {
  Serial.begin(115200);
#ifdef DUCK_FAULTS
  xTaskCreatePinnedToCore(faultTask, "fault", 3000, nullptr, 1, nullptr, 0);
#endif
  Serial2.begin(VC_BAUD, SERIAL_8N1, PIN_VC_RX, PIN_VC_TX);
  gpio_pullup_en((gpio_num_t)PIN_VC_RX);               // idle-high when the VC-02 is unplugged (no noise frames).  Never pinMode() here: it cuts the pin off the serial port
  Serial.printf("[voice] pin %d %s\n", PIN_VC_RX, perimanGetPinBusType(PIN_VC_RX) == ESP32_BUS_TYPE_UART_RX ? "is listening" : "IS NOT CONNECTED TO THE SERIAL PORT: program error");
  pinMode(PIN_PIR, INPUT_PULLDOWN);                    // unplugged sensor = no motion
  prefs.begin("duck-voice", false);
  for (int i = 0; i < 3; i++) if (!servo[i].attach(PIN_SERVO[i], i, 90 + TRIM[i])) Serial.printf("[servo] s%d could not start\n", i);     // servos first, whatever else is missing
  bus.begin(PIN_SDA, PIN_SCL);
  if (!digitalRead(PIN_SDA) || !digitalRead(PIN_SCL))
    Serial.printf("[i2c] wire held low: SDA=%d SCL=%d. A module without power or a short circuit\n", digitalRead(PIN_SDA), digitalRead(PIN_SCL));
  Serial.printf("[start] because of: %s\n", startedBy());
  i2cScan();
  imuBegin();
  xTaskCreatePinnedToCore(oledTask, "eyes", 6000, nullptr, 1, nullptr, 0);
  enableLoopWDT();                                     // if the program ever hangs, restart instead of freezing
  lastActivity = millis();
  runScript(S_WAKE, 4);
  Serial.println("Duck13 head ready. Type 'status' or 'act hello'.");
}

void loop() {
  static uint32_t lastFrameMs = 0; static String line; static int lastPir = 0;
  uint32_t now = millis();
  for (auto &v : servo) v.flush();

  while (Serial.available()) { char c = Serial.read(); if (c == '\n') { handleLine(line); line = ""; } else if (c != '\r' && line.length() < 80) line += c; }
  pollVoice();
  static uint32_t nextFind = 0;                        // a lost tilt sensor is looked for four times a second
  if (!imuOk && now > nextFind) { nextFind = now + 250; imuBegin(); }

  int pir = digitalRead(PIN_PIR);
  if (pir && !lastPir && now > 5000) {
    Serial.println("[pir] motion");
    if (mood == ASLEEP || mood == SLEEPY) touch(); else { lastActivity = now; if (!script) setMood(HAPPY, 1500); }
  }
  lastPir = pir;

  if (moodUntil && now > moodUntil) { mood = NORMAL; moodUntil = 0; }

  if (script) {                                         // scripted move
    if (now >= stepEnd) {
      if (++scriptIdx >= scriptLen) { script = nullptr; setMood(NORMAL); headFollow = true; }
      else { const Step &s = script[scriptIdx]; stepEnd = now + s.ms; yawT = s.yaw; gazeTX = s.gx; gazeTY = 0; mood = s.m; moodUntil = 0; }
    }
  } else if (mood != ASLEEP) {
    uint32_t idle = now - lastActivity;
    if (idle > SLEEP_AFTER) { setMood(ASLEEP); yawT = 0; Serial.println("[idle] asleep"); }
    else if (idle > SLEEPY_AFTER && mood == NORMAL) setMood(SLEEPY);
    if (now > nextSaccade) {                            // idle glances
      gazeTX = random(-100, 101) / 100.0f; gazeTY = random(-60, 61) / 100.0f;
      if (headFollow && random(3) == 0) yawT = gazeTX * 30;
      nextSaccade = now + random(1200, 4000);
    }
  }
  if (mood != ASLEEP && !blinkStart && now > nextBlink) {
    blinkStart = now; nextBlink = now + random(2000, 6000);
    if (random(5) == 0) nextBlink = now + 450;          // double blink
  }

  if (now - lastFrameMs >= 20) {                        // 50 Hz: IMU, ease gaze + servo, redraw
    if (lastFrameMs) slowest = max(slowest, now - lastFrameMs);
    lastFrameMs = now;
    imuReact(now);
    float g = (mood == ASLEEP || mood == SLEEPY) ? 0.08f : 0.35f;
    gazeX += (gazeTX - gazeX) * g; gazeY += (gazeTY - gazeY) * g;
    yaw += (yawT - yaw) * 0.12f;
    servo[0].write(YAW_CENTER + TRIM[0] - constrain(yaw, -YAW_RANGE, YAW_RANGE));
  }
}
