// Laptop test of Ducky's joint rules: the same code as on the ESP32.
//   g++ -std=c++17 -Wall -Wextra -fsanitize=address,undefined -O1 test_body.cpp -o /tmp/test_body && /tmp/test_body
#include "../duck/body.h"
#include <random>
#include <string>
static std::string heard; static int fails = 0, checks = 0, saves = 0; static BodyCal flash; static bool flashOk = true;
#define OK(x) do { checks++; if (!(x)) { fails++; printf("FAILED line %d: %s\n   last words: %s\n", __LINE__, #x, heard.c_str()); } } while (0)
struct Sim {
  Body b; uint32_t t = 1000;
  Sim(const BodyCal *c = nullptr) { b.say = [](const char *s) { heard += s; heard += '\n'; }; b.store = [](const BodyCal &c) { if (flashOk) { flash = c; saves++; } return flashOk; }; b.begin(c, t); }
  std::string cmd(const std::string &s) { heard.clear(); b.command(s.c_str(), t); return heard; }
  void run(float s) { for (int i = 0; i < s * 50; i++) { t += 20; b.tick(t, .02f); } }
  void one() { t += 20; b.tick(t, .02f); }
  void check(const std::string &j, float off = 0, bool wrong = false) {           // the whole procedure for one joint
    cmd("fitted " + j); cmd("on " + j); cmd("on " + j); cmd("jog " + j + " " + std::to_string(off)); run(2); cmd("zero " + j); cmd("jog " + j + " 8"); run(2);
    if (wrong) { cmd("flip " + j); cmd("go " + j + " 0"); run(2); cmd("jog " + j + " 8"); run(2); } cmd("ok " + j); cmd("go " + j + " 0"); run(2);
  }
};
bool has(const char *s) { return heard.find(s) != std::string::npos; }

int main() {
  { Sim s; s.run(5); OK(s.b.count() == 0);                                         // 1. nothing moves by itself
    for (int i = 0; i < NJ; i++) for (int k = 0; k < i; k++) OK(JOINT[i].pin != JOINT[k].pin);
    for (const JointDef &j : JOINT) { OK(j.lo <= 0 && j.hi >= 0 && j.home >= j.lo && j.home <= j.hi); OK(j.pin < 34 && !(j.pin >= 6 && j.pin <= 11) && j.pin != 0 && j.pin != 1 && j.pin != 3); }
    s.cmd("on l_knee"); s.cmd("on l_knee"); OK(s.b.count() == 0 && has("no horn")); s.cmd("go l_knee 20"); OK(s.b.count() == 0); }
  { Sim s; s.cmd("mid 4"); OK(s.b.count() == 0); s.cmd("mid 4"); OK(s.b.on[3] && s.b.servo(3) == 90);   // 2. the middle, only typed twice
    s.cmd("mid 5"); OK(!s.b.on[4] && has("first switch")); s.cmd("jog l_knee 5"); s.run(1); OK(s.b.servo(3) == 90);
    s.cmd("fitted l_knee"); OK(!s.b.on[3]); s.cmd("mid l_knee"); s.cmd("mid l_knee"); OK(!s.b.on[3]); }
  { Sim s; s.cmd("mid 4"); s.t += 21000; s.cmd("mid 4"); OK(!s.b.on[3]); s.cmd("mid 5"); s.cmd("mid 4"); OK(s.b.count() == 0); }   // too late, or another joint
  { Sim s; s.cmd("fitted l_knee"); s.cmd("on l_knee"); s.cmd("on l_knee"); s.cmd("go l_knee 70"); s.run(5); OK(s.b.pos[3] == 15);   // 3. unchecked: 15 degrees
    s.cmd("ok l_knee"); OK(s.b.cal.j[3].fit == FITTED); s.cmd("zero l_knee"); OK(has("tooth") && s.b.pos[3] == 15);
    s.cmd("go l_knee 6"); s.run(2); float a = s.b.servo(3); s.cmd("zero l_knee"); OK(s.b.servo(3) == a && s.b.pos[3] == 0 && s.b.cal.j[3].trim == 6);
    s.cmd("ok l_knee"); OK(s.b.cal.j[3].fit == FITTED); s.cmd("jog l_knee 8"); s.run(2); a = s.b.servo(3); s.cmd("flip l_knee"); OK(s.b.servo(3) == a && s.b.pos[3] == -8);
    s.cmd("ok l_knee"); OK(s.b.cal.j[3].fit == FITTED); s.cmd("go l_knee 0"); s.cmd("zero l_knee"); OK(has("moving")); s.run(1);
    s.cmd("jog l_knee 8"); s.run(1); OK(s.b.servo(3) < 96); s.cmd("ok l_knee"); OK(s.b.cal.j[3].fit == CHECKED);
    s.cmd("go l_knee 999"); s.run(5); OK(fabsf(s.b.pos[3] - 80) < .01f && has("limit")); s.cmd("go l_knee -90"); s.run(5); OK(s.b.pos[3] == -11);
    Sim n(&flash); OK(n.b.cal.j[3].fit == CHECKED && n.b.cal.j[3].dir == -1 && n.b.cal.j[3].trim == 6 && n.b.count() == 0);      // kept after a restart, but off
    n.cmd("reset l_knee"); OK(n.b.cal.j[3].fit == CHECKED); n.cmd("reset l_knee"); OK(n.b.cal.j[3].fit == LOOSE && n.b.cal.j[3].dir == 1); }
  { Sim s; s.cmd("fitted 4"); s.cmd("on 4"); OK(s.b.count() == 0 && has("STRAIGHT")); s.cmd("on 4"); OK(s.b.count() == 1); s.check("l_hip"); s.cmd("stop");      // on: only typed twice
    s.cmd("on 3"); OK(s.b.count() == 0); s.cmd("on 4"); s.cmd("on 3"); OK(s.b.count() == 0); s.cmd("on 3"); OK(s.b.on[2] && s.b.pos[2] == 0); }
  { Sim s; s.check("l_knee"); s.check("l_hip"); s.check("r_knee", -5, true); OK(s.b.count() == 3);                               // 4. speed, one at a time
    for (const char *j : {"l_knee", "l_hip", "r_knee"}) OK(s.b.cal.j[Body::find(j)].fit == CHECKED);
    s.cmd("pose home"); float p[NJ]; double top = 0; int most = 0;
    for (int k = 0; k < 400; k++) { memcpy(p, s.b.pos, sizeof p); s.one(); int m = 0; for (int i = 0; i < NJ; i++) { double v = fabs(s.b.pos[i] - p[i]) / .02; top = fmax(top, v); m += v > 0; } most = m > most ? m : most; }
    OK(top <= 30.1 && top > 29); OK(most == 1); OK(s.b.pos[3] == 57 && s.b.pos[2] == -29 && s.b.pos[11] == 57);
    s.cmd("supply big"); s.cmd("pose straight"); memcpy(p, s.b.pos, sizeof p); s.one(); int m = 0; for (int i = 0; i < NJ; i++) m += s.b.pos[i] != p[i]; OK(m == 3);
    for (const char *x : {"", "!", "stop", "off", "   ", "\r"}) { s.cmd("on l_knee"); s.cmd("on l_knee"); OK(s.b.count() > 0); s.cmd(x); OK(s.b.count() == 0); } }
  { Sim s; s.check("l_knee"); s.cmd("list"); s.run(59); OK(s.b.count() == 1); s.run(2); OK(s.b.count() == 0 && !strncmp(s.b.why, "nobody", 6));   // 5. switches itself off
    s.cmd("on l_knee"); s.cmd("on l_knee"); s.cmd("hold 300"); s.run(290); OK(s.b.count() == 1); s.run(11); OK(s.b.count() == 0); OK(s.b.idleMs == 60000); s.cmd("hold 99999"); OK(s.b.idleMs == 60000); s.cmd("hold nan"); OK(s.b.idleMs == 60000); }
  { Sim s; s.check("l_knee"); auto tilt = [&](float d, int n) { for (int i = 0; i < n; i++) { s.t += 20; s.b.tilt(d, s.t); s.b.tick(s.t, .02f); } };
    tilt(10, 50); OK(s.b.count() == 1); tilt(80, 5); OK(s.b.count() == 1); tilt(10, 5); tilt(80, 5); OK(s.b.count() == 1); tilt(80, 7); OK(s.b.count() == 0);
    s.cmd("on 4"); s.cmd("on 4"); tilt(80, 1); OK(s.b.count() == 0); tilt(0, 5); s.cmd("on 4"); s.cmd("on 4"); tilt(0, 10); OK(s.b.count() == 1);
    for (int i = 0; i < 20; i++) { s.t += 20; s.b.tick(s.t, .02f); } OK(s.b.count() == 0 && strstr(s.b.why, "sensor")); }
  { Sim s; s.check("l_knee"); s.cmd("go 4 40"); s.run(3); s.cmd("high 4"); OK(s.b.cal.j[3].hi == 40); s.cmd("go 4 70"); s.run(3); OK(s.b.pos[3] == 40); s.cmd("low 4"); OK(s.b.cal.j[3].lo == -11);
    s.cmd("recheck 4"); OK(!s.b.on[3] && s.b.cal.j[3].fit == FITTED && s.b.cal.j[3].hi == 80); }
  { BodyCal c = flash; c.j[3].trim = 9; Sim s(&c); OK(s.b.cal.j[3].fit == LOOSE); c = flash; c.j[2].hi = NAN; c.sum = calSum(c); Sim u(&c); OK(u.b.cal.j[2].hi == 28);   // 6. damaged memory
    memset((void *)&c, 0xFF, sizeof c); Sim v(&c); OK(v.b.cal.j[0].fit == LOOSE); flashOk = false; v.cmd("fitted 1"); OK(has("could not save")); flashOk = true; }
  for (const char *x : {"go", "go 4", "go 4 nan", "go 4 inf", "go 4 1e9", "go 4 5x", "go 99 5", "go -1 5", "jog", "zero", "on", "on 0", "mid", "pose", "pose x", "supply", "hold", "low", "foo", "on l_knee l_knee", "%s%n%d", "pose %s"}) { Sim s; s.check("l_knee"); float a = s.b.servo(3); s.cmd(x); s.run(1); OK(s.b.servo(3) == a); }
  // 7. a million random steps: whatever is typed, no rule is ever broken
  std::mt19937 r(7); static const char *C[] = {"mid", "fitted", "on", "on", "on", "off", "jog", "jog", "go", "go", "go", "zero", "zero", "flip", "ok", "ok", "low", "high", "recheck", "reset", "pose", "supply", "hold", "stop", "list"};
  static const char *X[] = {"home", "straight", "big", "small", "8", "-8", "300", "77", "-60", "3.5", "nan", "1e30", "-0", "zzz"}; Sim s; int everOn = 0, everChecked = 0; float worst = 0;
  for (int k = 0; k < 1000000; k++) {
    if (r() % 3 == 0) { std::string c = C[r() % 25]; int j = r() % 15; static std::string prev; c += (c == "pose" || c == "supply" || c == "hold") ? "" : " " + std::to_string(j); c += std::string(" ") + X[r() % 14]; if (r() % 3 == 0 && !prev.empty()) c = prev; prev = c; heard.clear(); s.b.command(c.c_str(), s.t); }
    if (r() % 400 == 0) s.check(std::to_string(1 + r() % 13), (int)(r() % 23) - 11, r() % 2);
    if (r() % 40 == 0) s.b.tilt(r() % 90, s.t);
    bool was[NJ]; float a[NJ]; int moved = 0; for (int i = 0; i < NJ; i++) { was[i] = s.b.on[i]; a[i] = s.b.servo(i); }
    int ms = r() % 50 ? 20 : r() % 3000; s.t += ms; s.b.tick(s.t, ms * .001f);
    for (int i = 0; i < NJ; i++) {
      float v = s.b.servo(i), d = fabsf(v - a[i]), lo, hi; s.b.range(i, lo, hi); worst = fmaxf(worst, d); moved += d > 0; everOn += s.b.on[i]; everChecked += s.b.cal.j[i].fit == CHECKED;
      if (!(v >= 3 && v <= 177) || d > 1.5001f || (!was[i] && s.b.on[i]) || (d > 0 && !s.b.on[i]) || (s.b.on[i] && s.b.want[i] != s.b.pos[i] && (s.b.want[i] < lo - .001f || s.b.want[i] > hi + .001f)) || fabsf(s.b.cal.j[i].trim) > 10) { fails++; printf("RULE BROKEN step %d joint %d servo %f d %f\n", k, i, v, d); k = 2000000; break; }
      if (s.b.cal.j[i].fit == LOOSE && v != 90) { fails++; printf("loose servo not in the middle\n"); k = 2000000; break; } }
    if (!s.b.strong && moved > 1) { fails++; printf("two joints moved at once\n"); break; }
  }
  OK(everOn > 1000); OK(everChecked > 1000); BodyCal c = s.b.cal; c.sum = calSum(c); OK(s.b.sane(c));
  printf("%d checks, %d failed.  Random test: %d joint-steps on, %d checked, biggest step %.2f degrees\n", checks, fails, everOn, everChecked, worst); return fails != 0;
}
