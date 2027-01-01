// Ducky's 13 joints: where they may go, how fast, and every rule that keeps the legs from breaking.
// Plain C++ without Arduino, so that exactly this code is also tested on a laptop (../test/test_body.cpp).
//
// Rules
//   1. After power-on no servo gets a signal: nothing moves until somebody types a command.
//   2. A servo that is switched on may jump to its start angle (it can't tell us where it is), so that needs the same command twice.
//   3. Joints move slowly, and with the small adapter only one at a time.
//   4. A joint that is not checked yet moves 15 degrees at most.  A checked one stays inside the limits of the 3D model.
//   5. stop, an empty line, '!', a big tilt, a lost tilt sensor, a minute without a command: all servos off.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

struct JointDef { const char *name, *full; uint8_t pin; bool big; float lo, hi, home; int8_t dir; const char *plus; };

// 0 degrees = straight leg, foot flat, head level and looking ahead.  Limits and pose: build13.RANGE and HOME.
// dir: +1 if a growing servo angle moves the joint the + way.  From the 3D model, for servos that turn anticlockwise; the check finds out.
const int NJ = 13;
const JointDef JOINT[NJ] = {
  {"l_yaw",   "left_hip_yaw",    2, false, -17, 17,   0, -1, "toes turn to the duck's left"},
  {"l_roll",  "left_hip_roll",   4, true,  -17, 17,   0,  1, "foot moves to the duck's left"},
  {"l_hip",   "left_hip_pitch", 13, true,  -45, 28, -29,  1, "leg swings back"},
  {"l_knee",  "left_knee",      17, true,  -11, 80,  57,  1, "knee bends, foot goes back"},
  {"l_ankle", "left_ankle",     18, true,  -68, 45, -29,  1, "toes point down"},
  {"neck",    "neck_pitch",      5, false, -20, 34,   0,  1, "neck leans forward"},
  {"nod",     "head_pitch",     14, false, -45, 45,   0,  1, "duck looks down"},
  {"head",    "head_yaw",       15, false, -60, 60,   0,  1, "duck looks to its left"},
  {"r_yaw",   "right_hip_yaw",  12, false, -17, 17,   0, -1, "toes turn to the duck's left"},
  {"r_roll",  "right_hip_roll", 19, true,  -17, 17,   0,  1, "foot moves to the duck's left"},
  {"r_hip",   "right_hip_pitch",23, true,  -45, 28, -29, -1, "leg swings back"},
  {"r_knee",  "right_knee",     25, true,  -11, 80,  57, -1, "knee bends, foot goes back"},
  {"r_ankle", "right_ankle",    26, true,  -68, 45, -29, -1, "toes point down"},
};

enum Fit : uint8_t { LOOSE, FITTED, CHECKED };            // nothing on the servo / horn and part are on / zero and direction are right
struct JointCal { float trim, lo, hi; int8_t dir; uint8_t fit; uint8_t pad[2]; };
struct BodyCal { uint32_t magic; JointCal j[NJ]; uint32_t sum; };
const uint32_t CAL_MAGIC = 0x44554B31;                    // "DUK1": change it when the layout changes

inline uint32_t calSum(const BodyCal &c) {
  uint32_t h = 2166136261u; const uint8_t *p = (const uint8_t *)&c;
  for (size_t i = 0; i < offsetof(BodyCal, sum); i++) h = (h ^ p[i]) * 16777619u;
  return h;
}

struct Body {
  static constexpr float SPEED = 30, FREE_MOVE = 15, MAX_TRIM = 10, SERVO_LO = 3, SERVO_HI = 177, TILT_MAX = 50;
  static constexpr uint32_t CONFIRM_MS = 20000, IDLE_MS = 60000, TILT_MS = 200, IMU_MS = 300;

  BodyCal cal; bool on[NJ]; float pos[NJ], want[NJ];      // joint degrees
  bool zeroed[NJ], jogged[NJ];
  int mover = -1; bool strong = false;                    // strong supply: all joints may move together
  uint32_t lastCmd = 0, idleMs = IDLE_MS, tiltSince = 0, imuSeen = 0; bool tilted = false, imuUsed = false;
  char why[80] = "power on";                              // why the servos are off
  void (*say)(const char *) = nullptr; bool (*store)(const BodyCal &) = nullptr;
  int askJ = -1; char askC = 0; uint32_t askT = 0;        // a command waiting to be typed a second time

  // ---- start
  void defaults() {
    memset(&cal, 0, sizeof cal); cal.magic = CAL_MAGIC;
    for (int i = 0; i < NJ; i++) loosen(i);
  }
  void loosen(int i) { cal.j[i].trim = 0; cal.j[i].lo = JOINT[i].lo; cal.j[i].hi = JOINT[i].hi; cal.j[i].dir = JOINT[i].dir; cal.j[i].fit = LOOSE; zeroed[i] = jogged[i] = false; }
  bool sane(const BodyCal &c) const {
    if (c.magic != CAL_MAGIC || c.sum != calSum(c)) return false;
    for (int i = 0; i < NJ; i++) {
      const JointCal &k = c.j[i];
      if (!(fabsf(k.trim) <= MAX_TRIM) || !(k.lo >= JOINT[i].lo) || !(k.hi <= JOINT[i].hi) || !(k.lo <= 0) || !(k.hi >= 0) || !(k.hi - k.lo >= 5) || (k.dir != 1 && k.dir != -1) || k.fit > CHECKED) return false;
    }
    return true;
  }
  bool begin(const BodyCal *saved, uint32_t now) {        // false: nothing usable was saved
    defaults(); bool ok = saved && sane(*saved); if (ok) cal = *saved;
    for (int i = 0; i < NJ; i++) { on[i] = false; pos[i] = want[i] = 0; zeroed[i] = jogged[i] = false; }
    lastCmd = now; return ok;
  }

  // ---- limits
  float servo(int i) const { float a = 90 + cal.j[i].trim + cal.j[i].dir * pos[i]; return a < SERVO_LO ? SERVO_LO : a > SERVO_HI ? SERVO_HI : a; }
  void range(int i, float &lo, float &hi) const {
    const JointCal &k = cal.j[i];
    if (k.fit == CHECKED) { lo = k.lo; hi = k.hi; } else if (k.fit == FITTED) { lo = -FREE_MOVE; hi = FREE_MOVE; } else { lo = hi = 0; return; }
    float a = (SERVO_LO - 90 - k.trim) * k.dir, b = (SERVO_HI - 90 - k.trim) * k.dir; if (a > b) { float t = a; a = b; b = t; }
    if (lo < a) lo = a;
    if (hi > b) hi = b;
  }
  bool aim(int i, float deg) {                            // false: it was cut to the limit
    if (!(deg == deg)) return false;                      // not a number
    float lo, hi; range(i, lo, hi); want[i] = deg < lo ? lo : deg > hi ? hi : deg; return want[i] == deg;
  }

  // ---- off
  int count() const { int n = 0; for (bool b : on) n += b; return n; }
  void stop(const char *reason) {
    bool any = count() > 0;
    for (int i = 0; i < NJ; i++) { on[i] = false; want[i] = pos[i]; }
    mover = -1; askC = 0; idleMs = IDLE_MS;
    if (any) { snprintf(why, sizeof why, "%s", reason); out("[STOP] all servos off: %s", reason); }
  }

  // ---- every 20 ms
  void tick(uint32_t now, float dt) {
    if (count() && now - lastCmd > idleMs) { stop("nobody typed anything for a while"); return; }
    if (imuUsed && count() && now - imuSeen > IMU_MS) { imuUsed = false; stop("the tilt sensor stopped answering"); return; }
    if (!(dt > 0)) return;
    if (dt > 0.05f) dt = 0.05f;                           // after a pause: no catching up
    float step = SPEED * dt;
    if (mover >= 0 && (!on[mover] || pos[mover] == want[mover])) mover = -1;
    for (int i = 0; i < NJ; i++) {
      if (!on[i] || pos[i] == want[i]) continue;
      if (!strong) { if (mover < 0) mover = i; if (mover != i) continue; }
      float e = want[i] - pos[i]; pos[i] = fabsf(e) <= step ? want[i] : pos[i] + (e > 0 ? step : -step);
    }
  }
  void tilt(float deg, uint32_t now) {                    // only called with a good reading and a saved level
    imuSeen = now; imuUsed = true;
    if (!(deg > TILT_MAX)) { tilted = false; return; }
    if (!tilted) { tilted = true; tiltSince = now; }
    if (count() && now - tiltSince >= TILT_MS) stop("Ducky is tipping over");
  }

  // ---- talking
  template <class... A> void out(const char *f, A... a) { char b[240]; snprintf(b, sizeof b, f, a...); if (say) say(b); }
  void out(const char *s) { if (say) say(s); }
  void save() { cal.sum = calSum(cal); if (store && !store(cal)) out("[!] could not save"); }
  static int find(const char *s) {
    char *e; long n = strtol(s, &e, 10); if (*s && !*e) return n >= 1 && n <= NJ ? n - 1 : -1;
    for (int i = 0; i < NJ; i++) if (!strcmp(s, JOINT[i].name) || !strcmp(s, JOINT[i].full)) return i;
    return -1;
  }
  bool twice(char c, int j, uint32_t now) {               // true when the same command came a second time
    if (askC == c && askJ == j && now - askT <= CONFIRM_MS) { askC = 0; return true; }
    askC = c; askJ = j; askT = now; return false;
  }
  void show(int i) {
    static const char *F[] = {"loose", "fitted", "CHECKED"}; float lo, hi; range(i, lo, hi); const JointCal &k = cal.j[i];
    out("%2d %-8s pin %2d  %-7s %-3s now %4.0f  limits %4.0f..%-3.0f zero %+5.1f%s", i + 1, JOINT[i].name, JOINT[i].pin, F[k.fit], on[i] ? "ON" : "off", pos[i], lo, hi, k.trim, k.dir != JOINT[i].dir ? "  turned round" : "");
  }
  void help() {
    out("STOP: press Enter on an empty line, or type !");
    out("fit a horn:   mid l_knee   off   (fit the horn)   fitted l_knee");
    out("check:        on l_knee   jog l_knee 2   zero l_knee   jog l_knee 8   flip l_knee (if it went the wrong way)   ok l_knee");
    out("move:         go l_knee 30   pose straight   pose home   (only joints that are on)");
    out("limits:       low l_knee / high l_knee (the limit is where it is now)   recheck l_knee   reset l_knee");
    out("other:        list   status   level   hold 300 (seconds before it switches off by itself)   supply small / big   off [joint]");
  }

  // one typed line.  false: not one of ours
  bool command(const char *line, uint32_t now) {
    char b[80]; snprintf(b, sizeof b, "%s", line); char *w[4]; int n = 0;
    for (char *p = strtok(b, " \t\r\n"); p && n < 4; p = strtok(nullptr, " \t\r\n")) w[n++] = p;
    if (!n || !strcmp(w[0], "!") || !strcmp(w[0], "stop")) { lastCmd = now; if (!count()) out("[stop] all servos are off"); stop("you typed stop"); return true; }
    lastCmd = now; const char *c = w[0];
    if (!strcmp(c, "help") || !strcmp(c, "?")) { help(); return true; }
    if (!strcmp(c, "list")) { for (int i = 0; i < NJ; i++) show(i); return true; }
    if (!strcmp(c, "off") && n == 1) { stop("you typed off"); return true; }
    if (!strcmp(c, "supply")) {
      if (n == 2 && !strcmp(w[1], "big")) { strong = true; out("[supply] big: joints move together.  Only with 10 A or more"); }
      else if (n == 2 && !strcmp(w[1], "small")) { strong = false; out("[supply] small: one joint at a time"); }
      else out("supply small, or supply big");
      return true;
    }
    if (!strcmp(c, "hold")) {
      float s = 0; if (n != 2 || !number(w[1], s) || s < 10 || s > 600) { out("hold 10 to 600 (seconds)"); return true; }
      idleMs = (uint32_t)(s * 1000); out("[hold] switches off after %.0f s without a command, until the next stop", s); return true;
    }
    if (!strcmp(c, "pose")) { pose(n == 2 ? w[1] : ""); return true; }

    static const char *J[] = {"mid", "fitted", "on", "off", "jog", "go", "zero", "flip", "ok", "low", "high", "recheck", "reset"};
    bool mine = false; for (const char *k : J) mine |= !strcmp(c, k);
    if (!mine) return false;
    int i = n > 1 ? find(w[1]) : -1;
    if (i < 0) { out("which joint?  A number 1-13 or a name: type list"); return true; }
    JointCal &k = cal.j[i]; const char *nm = JOINT[i].name;
    if (!strcmp(c, "off")) { on[i] = false; want[i] = pos[i]; out("[%s] off", nm); return true; }

    if (!strcmp(c, "mid")) {
      if (k.fit != LOOSE) { out("[%s] already has its horn on: the middle could break the leg.  Use on, or reset", nm); return true; }
      for (int o = 0; o < NJ; o++) if (on[o] && o != i) { out("[%s] first switch %s off", nm, JOINT[o].name); return true; }
      if (!twice('m', i, now)) { out("[%s] NOTHING may be on this servo but a bare horn: it jumps.  Fingers away, then type it again", nm); return true; }
      pos[i] = want[i] = 0; on[i] = true; out("[%s] in its middle (pin %d).  Now: off, then fit the horn with the leg straight", nm, JOINT[i].pin); return true;
    }
    if (!strcmp(c, "fitted")) {
      if (k.fit != LOOSE) { out("[%s] was already fitted", nm); return true; }
      on[i] = false; k.fit = FITTED; save(); out("[%s] fitted.  Next: hold it straight by hand and type on %s", nm, nm); return true;
    }
    if (!strcmp(c, "reset")) {
      if (on[i]) { out("[%s] switch it off first", nm); return true; }
      if (!twice('r', i, now)) { out("[%s] forgets its zero, direction and limits.  Type it again to do it", nm); return true; }
      loosen(i); pos[i] = want[i] = 0; save(); out("[%s] is loose again", nm); return true;
    }
    if (k.fit == LOOSE) { out("[%s] has no horn yet: first mid %s, then fitted %s", nm, nm, nm); return true; }
    if (!strcmp(c, "on")) {
      if (on[i]) { out("[%s] is already on", nm); return true; }
      if (!twice('o', i, now)) { out("[%s] put it STRAIGHT (0) by hand, or it jumps there.  Hands away, then type it again", nm); return true; }
      pos[i] = want[i] = 0; on[i] = true; out("[%s] on, at 0", nm); return true;
    }
    if (!strcmp(c, "recheck")) { k.fit = FITTED; k.lo = JOINT[i].lo; k.hi = JOINT[i].hi; zeroed[i] = jogged[i] = false; on[i] = false; want[i] = pos[i]; save(); out("[%s] off, to be checked again", nm); return true; }
    if (!on[i]) { out("[%s] is off: type on %s", nm, nm); return true; }

    if (!strcmp(c, "jog") || !strcmp(c, "go")) {
      float d; if (n != 3 || !number(w[2], d)) { out("%s %s and how many degrees", c, nm); return true; }
      bool full = aim(i, *c == 'j' ? want[i] + d : d); if (*c == 'j' && zeroed[i] && fabsf(d) >= 5) jogged[i] = true;
      out("[%s] to %.1f%s.  + means: %s", nm, want[i], full ? "" : " (that is its limit)", JOINT[i].plus); return true;
    }
    if (pos[i] != want[i]) { out("[%s] is still moving, wait a moment", nm); return true; }
    if (!strcmp(c, "zero")) {
      if (k.fit == CHECKED) { out("[%s] is checked already: recheck %s first", nm, nm); return true; }
      float t = k.trim + k.dir * pos[i];
      if (fabsf(t) > MAX_TRIM) { out("[%s] is %.0f degrees off: take the horn off and put it on one tooth further", nm, t); return true; }
      k.trim = t; pos[i] = want[i] = 0; zeroed[i] = true; jogged[i] = false; save(); out("[%s] this is straight now.  Next: jog %s 8 and watch: %s?", nm, nm, JOINT[i].plus); return true;
    }
    if (!strcmp(c, "flip")) {
      if (k.fit == CHECKED) { out("[%s] is checked already: recheck %s first", nm, nm); return true; }
      k.dir = -k.dir; pos[i] = -pos[i]; want[i] = -want[i]; jogged[i] = false; save(); out("[%s] turned round.  Type go %s 0, then jog %s 8 again", nm, nm, nm); return true;
    }
    if (!strcmp(c, "ok")) {
      if (k.fit == CHECKED) { out("[%s] is checked already", nm); return true; }
      if (!zeroed[i] || !jogged[i]) { out("[%s] first zero %s, then jog %s 8 to see the direction", nm, nm, nm); return true; }
      k.fit = CHECKED; save(); float lo, hi; range(i, lo, hi); out("[%s] CHECKED.  It may go from %.0f to %.0f now", nm, lo, hi); return true;
    }
    // low / high: the real robot touches earlier than the model
    if (k.fit != CHECKED) { out("[%s] must be checked first", nm); return true; }
    if (*c == 'l' ? pos[i] > 0 : pos[i] < 0) { out("[%s] straight (0) must stay inside the limits", nm); return true; }
    if (*c == 'l' ? pos[i] > k.hi - 5 : pos[i] < k.lo + 5) { out("[%s] the limits would be too close together", nm); return true; }
    (*c == 'l' ? k.lo : k.hi) = pos[i]; save(); out("[%s] limits are %.0f to %.0f", nm, k.lo, k.hi); return true;
  }
  void pose(const char *p) {
    bool h = !strcmp(p, "home"); if (!h && strcmp(p, "straight")) { out("pose straight, or pose home"); return; }
    int n = 0; for (int i = 0; i < NJ; i++) if (on[i] && cal.j[i].fit == FITTED) { out("[pose] %s is not checked yet", JOINT[i].name); return; }
    for (int i = 0; i < NJ; i++) if (on[i] && cal.j[i].fit == CHECKED) { aim(i, h ? JOINT[i].home : 0); n++; }
    out("[pose] %s: %d joints%s", p, n, strong ? "" : ", one after the other");
  }
  static bool number(const char *s, float &v) { char *e; v = strtof(s, &e); return *s && !*e && v == v && fabsf(v) < 1000; }
};
