// speed_hold — cruise control for ONE side's wheels (12-29, Jasper's idea: "fix the speed, not the force").
//   force = the value the floor table says (base) + a slow correction. Raise SLOWLY while the wheel is too slow,
//   drop AT ONCE when it runs faster than asked (a mat lets go → the leftover force would shoot the robot off).
// No ROS, no clock inside → tests/speed_hold_test.cpp runs it on fake floors.
//
// Feedback is coarse (steps of ~0.047 m/s every 50 ms; 0.08 m/s reads as 0.05/0.09/0.05...) → the slow part looks at the
// average of the last kWindow ticks, the fast part at single readings that a wheel at the asked speed never gives.
#pragma once
#include <algorithm>
#include <cmath>

namespace scr_ugv02
{
class SpeedHold
{
public:
  static constexpr double kUp = 60.0;          // PWM/s, raising (30 → 70 takes 0.7 s)
  static constexpr double kDown = 200.0;       // PWM/s, lowering when the average is a little too fast
  static constexpr double kFastOver = 0.05;    // m/s above the asked speed in ONE reading → back to base now
  static constexpr double kStallLimit = 3.0;   // s at the force limit without turning → off (motor heat)
  static constexpr int kWindow = 6;            // ticks (0.3 s)

  void reset() {force_ = 0.0; dir_ = 0; n_ = 0; at_cap_ = 0.0; dead_ = false;}

  // speed: asked m/s (signed), meas: this wheel's speed now, base: table PWM for that speed on a bare floor,
  // cap: force limit, dt: s since the last call → signed PWM
  double step(double speed, double meas, double base, double cap, double dt) {
    const int dir = speed > 0 ? 1 : (speed < 0 ? -1 : 0);
    if (dir == 0) {reset(); return 0.0;}
    if (dir != dir_) {reset(); dir_ = dir; force_ = std::min(base, cap);}   // new push → start from the table
    if (dead_) {return 0.0;}                                                // gave up → stays off until reset/reversal

    const double want = std::abs(speed), v = dir * meas;
    ring_[n_ % kWindow] = v; ++n_;
    const int k = std::min(n_, kWindow);
    double avg = 0.0;
    for (int i = 0; i < k; ++i) {avg += ring_[i];}
    avg /= k;

    if (v > want + kFastOver) {
      force_ = std::min(force_, base);                       // let go → table force NOW, no ramp, no waiting for "escaped"
      n_ = 0;                                                // old slow readings must not push it up again
    } else if (avg > 1.25 * want) {
      force_ = std::max(0.7 * base, force_ - kDown * dt);
    } else if (avg < 0.75 * want) {
      force_ += kUp * dt;
    }
    force_ = std::clamp(force_, 0.0, cap);

    at_cap_ = (force_ >= cap - 0.5 && avg < 0.01) ? at_cap_ + dt : 0.0;
    if (at_cap_ > kStallLimit) {dead_ = true; return 0.0;}
    return dir * force_;
  }

  bool dead() const {return dead_;}

private:
  double force_{0.0}, at_cap_{0.0};
  double ring_[kWindow]{};
  int dir_{0}, n_{0};
  bool dead_{false};
};
}  // namespace scr_ugv02
