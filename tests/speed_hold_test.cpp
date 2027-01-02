// speed_hold test on fake floors (no ROS, no robot):  g++ -std=c++17 -I src/scr_ugv02/include tests/speed_hold_test.cpp -o /tmp/sht && /tmp/sht
// Wheel model: steady speed from the 11-03 table (PWM 30 = 0.08, 80 = 0.34 m/s) minus the extra force the floor eats;
//   needs `stick` PWM to start turning, 0.1 s motor lag, feedback in 0.047 m/s steps one 50 ms tick late (as in the 12-28 log).
#include <cstdio>
#include <functional>
#include "scr_ugv02/speed_hold.hpp"
struct Floor {double stick, drag;};                      // PWM to break away, PWM lost while rolling
struct Out {double far, vmax, after_cm, top, t_move; bool dead;};
static Out run(std::function<Floor(double)> floor, double release, double cap, double secs, int n_late = 1) {
  scr_ugv02::SpeedHold h; double x = 0, v = 0, pwm = 0, rem = 0; double hist[8] = {};
  Out o{0, 0, 0, 0, -1, false}; double x_rel = -1, x_005 = -1; double t_rel = -1;
  for (int i = 0; i < secs * 1000; ++i) {
    const double t = i * 1e-3;
    if (i % 50 == 0) {
      double q = (v * 0.05 + rem); int steps = static_cast<int>(q / 0.00235); rem = q - steps * 0.00235;   // odometer-like steps
      for (int k = 7; k > 0; --k) {hist[k] = hist[k - 1];}
      hist[0] = steps * 0.047;
      pwm = h.step(0.08, hist[n_late], 30.0, cap, 0.05);
      o.top = std::max(o.top, pwm);
    }
    const Floor f = floor(x);
    const double eff = pwm - f.drag;
    double goal = std::max(0.0, eff <= 15 ? 0.0 : 0.08 + (eff - 30) * 0.0052);
    if (v < 1e-3 && pwm < f.stick) {goal = 0;}
    v += (goal - v) * 1e-3 / 0.1; x += v * 1e-3;
    if (v > 0.02 && o.t_move < 0) {o.t_move = t;}
    if (release >= 0 && x >= release && x_rel < 0) {x_rel = x; t_rel = t;}
    if (x_rel >= 0) {o.vmax = std::max(o.vmax, v); if (t - t_rel > 0.1 && v < 0.12 && x_005 < 0) {x_005 = x; o.after_cm = 100 * (x - x_rel);}}
  }
  o.far = x; o.dead = h.dead(); return o;
}
int main() {
  int bad = 0;
  auto check = [&](const char * name, bool ok, const Out & o) {
    std::printf("%s %-34s far %.2f m  top PWM %.0f  start %.1f s  after release: vmax %.2f m/s, back to calm in %.1f cm%s\n",
      ok ? "ok  " : "FAIL", name, o.far, o.top, o.t_move, o.vmax, o.after_cm, o.dead ? "  (gave up)" : "");
    bad += !ok;
  };
  Out o = run([](double) {return Floor{25, 0};}, 0, 70, 10);
  check("bare floor 10 s", o.far > 0.6 && o.far < 1.05 && o.top < 50 && o.vmax < 0.16, o);
  for (double s : {45.0, 55.0, 65.0}) {
    for (double drag : {10.0, 25.0, 35.0}) {
      o = run([=](double x) {return x < 0.2 ? Floor{s, drag} : Floor{25, 0};}, 0.2, 70, 12);
      char n[64]; std::snprintf(n, sizeof n, "mat stick %.0f drag %.0f, then floor", s, drag);
      check(n, o.far > 0.35 && o.vmax < 0.24 && o.after_cm < 5.0, o);
    }
  }
  o = run([](double x) {return x < 0.01 ? Floor{99, 60} : Floor{25, 0};}, 0.01, 100, 8);
  check("worst: lets go at PWM 99", o.far > 0.3 && o.after_cm < 8.0, o);
  o = run([](double) {return Floor{400, 0};}, -1, 70, 8);
  check("wall: stays put, gives up", o.far < 0.001 && o.dead, o);
  if (bad) {std::printf("%d FAILED\n", bad);} else {std::printf("all ok\n");}
  return bad;
}
