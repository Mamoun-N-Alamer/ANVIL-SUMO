// Match simulator: runs the real firmware logic (brain.h + heading_lqr.h) against a
// simplified robot, ring and passive opponent. Also runs the original stateless
// strategy for comparison. Exits non-zero if the new controller fails its limits.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include "../anvil_robot/heading_lqr.h"
#include "../anvil_robot/brain.h"
namespace old_strategy {
#include "../anvil_nano/strategy.h"
}
using std::cos; using std::sin; using std::hypot;
const double RING = 0.77, WHITE = 0.05, G = 9.81, DT = 0.001;
const double WR = 0.026, WB = 0.141, KT = 7.5*0.0980665/12, KW = 7.5*0.0980665/104.72;
const double OPP_R = 0.09;
enum Which { NEW, OLD };

struct Robot {
  double x, y, th, v = 0, w = 0, m, mu, scrub, J;
  void at(double px, double py, double& X, double& Y) const {
    X = x + px*cos(th) - py*sin(th); Y = y + px*sin(th) + py*cos(th);
  }
  bool white(double px, double py) const {
    double X, Y; at(px, py, X, Y); return hypot(X, Y) > RING - WHITE;
  }
  bool ray(double px, double py, double a, double range, double half,
           double ox, double oy) const {
    double X, Y; at(px, py, X, Y);
    const double dx = ox-X, dy = oy-Y, d = hypot(dx, dy);
    if (d < OPP_R) return true;
    const double e = std::remainder(std::atan2(dy, dx) - th - a, 2*M_PI);
    return d - OPP_R < range && std::fabs(e) < half + std::asin(OPP_R/d);
  }
  // resist = opponent friction force when in contact
  void move(double ul, double ur, double resist) {
    const double lim = mu*m*G*0.8/2;  // 80 % of the weight on the wheels
    auto force = [&](double u, double gs) {
      return std::max(-lim, std::min(lim, (KT*u - KW*gs/WR)/WR)); };
    const double fl = force(ul, v - w*WB/2), fr = force(ur, v + w*WB/2);
    double F = fl + fr;
    if (resist > 0) F = (v > 0.005) ? F - resist : (F > resist ? F - resist : std::min(F, 0.0));
    double T = (fr - fl)*WB/2;
    if (std::fabs(w) > 0.02) T -= std::copysign(scrub, w);
    else T = std::fabs(T) > scrub ? T - std::copysign(scrub, T) : -w*J/DT;
    v += F/m*DT; w += T/J*DT;
    x += v*cos(th)*DT; y += v*sin(th)*DT; th += w*DT;
  }
};

struct Tally { int tooHeavy = 0, n = 0, lost = 0, won = 0, stuck = 0; double time = 0; };

void match(Which which, unsigned seed, bool opponent, Tally& t) {
  std::mt19937 g(seed);
  auto U = [&](double a, double b) { return std::uniform_real_distribution<>(a, b)(g); };
  std::normal_distribution<> N(0, 1);
  Robot r;
  const double r0 = U(0, 0.45), a0 = U(-M_PI, M_PI);
  r.x = r0*cos(a0); r.y = r0*sin(a0); r.th = U(-M_PI, M_PI);
  r.m = U(1.5, 3.0); r.mu = U(0.6, 1.0);
  r.J = r.m*(0.198*0.198+0.174*0.174)/12*U(0.8, 1.3);
  r.scrub = U(0.05, 0.25);
  double ox = 99, oy = 99; const double om = U(0.8, 3.0), omu = U(0.3, 0.6);
  if (opponent) do { const double q = U(0, 0.5), b = U(-M_PI, M_PI); ox = q*cos(b); oy = q*sin(b); }
    while (hypot(ox-r.x, oy-r.y) < 0.28);
  const double gain = U(0.97, 1.03), bias = U(-0.01, 0.01);  // gyro errors
  // No strategy can push a block whose friction beats the robot's own grip
  if (opponent && om*omu > 0.95*r.mu*r.m*0.8) { t.tooHeavy++; return; }
  double est = 0, ul = 0, ur = 0, nl = 0, nr = 0, moved = 0, iv = 0, iw = 0;
  anvil::Brain brain; brain.start(0, 0);
  t.n++;
  for (int ms = 0; ms < 60000; ms++) {
    if (ms % 5 == 0) {
      ul = nl; ur = nr;  // one full sample of delay
      const bool ir[3] = { r.ray(0.130, 0, 0, 2.0, 0.08, ox, oy),
                           r.ray(0.082, 0.073, 1.059, 0.8, 0.03, ox, oy),
                           r.ray(0.082, -0.073, -1.059, 0.8, 0.03, ox, oy) };
      const bool e[4] = { r.white(0.112, 0.042), r.white(0.112, -0.042),
                          r.white(-0.034, 0.044), r.white(-0.034, -0.044) };
      if (which == NEW) {
        const double w = r.w*gain + bias + 0.02*N(g);
        est += w*0.005;
        const anvil::Inputs in = {ir[0], ir[1], ir[2], e[0], e[1], e[2], e[3]};
        const anvil::Target c = brain.step(in, (float)est, ms);
        anvil::Wheels o = {0, 0};
        if (c.mode != anvil::M_LIFTED)
          o = anvil::headingLqr(c.driveVolts, c.heading, c.rate, (float)est, (float)w, c.steerLimit);
        nl = o.left; nr = o.right;
      } else {
        // The original needs a speed controller it does not have. Give it a perfect-sensor one.
        old_strategy::anvil::Inputs in = {true, ir[0], ir[1], ir[2], e[0], e[1], e[2], e[3]};
        const auto c = old_strategy::anvil::chooseCommand(in);
        const double ev = c.linearMmPerS/1000.0 - r.v, ew = c.yawMradPerS/1000.0 - r.w;
        iv = std::max(-8., std::min(8., iv + 40*ev*0.005));
        iw = std::max(-8., std::min(8., iw + 20*ew*0.005));
        const double d = 12*ev + iv, u = 2*ew + iw;
        nl = std::max(-11., std::min(11., d-u)); nr = std::max(-11., std::min(11., d+u));
      }
    }
    // Contact: opponent in front of the 106 mm wide nose
    double resist = 0;
    const double dx = ox-r.x, dy = oy-r.y;
    const double fx = dx*cos(r.th)+dy*sin(r.th), fy = -dx*sin(r.th)+dy*cos(r.th);
    const bool touch = fx > 0 && fx < 0.131+OPP_R && std::fabs(fy) < 0.099;
    if (touch) resist = om*omu*G;
    r.move(ul, ur, resist);
    if (touch) { const double p = 0.131+OPP_R-fx; if (p > 0) { ox += p*cos(r.th); oy += p*sin(r.th); } }
    if (hypot(ox, oy) > RING && opponent) { t.won++; t.time += ms*0.001; return; }
    double cx, cy; r.at(0.033, 0, cx, cy);  // tips over once its centre of mass is outside
    if (hypot(cx, cy) > RING || hypot(r.x, r.y) > RING) { t.lost++; return; }
    moved = 0.999*moved + 0.001*(std::fabs(r.v) + 0.05*std::fabs(r.w));
  }
  if (moved < 0.005) t.stuck++;
}

int main(int argc, char** argv) {
  const int n = argc > 1 ? std::atoi(argv[1]) : 1000;
  const unsigned seed = argc > 2 ? std::atoi(argv[2]) : 1000;
  bool ok = true;
  for (Which w : {OLD, NEW}) for (bool opp : {false, true}) {
    Tally t;
    for (int i = 0; i < n; i++) match(w, seed+i, opp, t);
    std::printf("%-9s %-12s drove out %5.1f%%  frozen %5.1f%%", w == NEW ? "LQR" : "original",
                opp ? "vs block" : "empty ring", 100.*t.lost/t.n, 100.*t.stuck/t.n);
    if (opp) std::printf("  pushed block out %5.1f%% (mean %.1f s)", 100.*t.won/t.n, t.won ? t.time/t.won : 0);
    if (t.tooHeavy) std::printf("  [%d blocks too heavy, skipped]", t.tooHeavy);
    std::printf("\n");
    if (w == NEW && (t.lost > t.n/100 || t.stuck > t.n/100 || (opp && t.won < t.n*0.95))) ok = false;
  }
  // 60.7 degree turn, the angle of a side sensor
  int worst = 0; double over = 0;
  for (double m : {1.5, 2.0, 3.0}) for (double mu : {0.6, 1.0}) for (double sc : {0.05, 0.25}) {
    Robot r{}; r.m = m; r.mu = mu; r.scrub = sc; r.J = m*(0.198*0.198+0.174*0.174)/12;
    anvil::Wheels o = {0,0}, nx = {0,0}; int last = 0; double pk = 0;
    for (int ms = 0; ms < 2000; ms++) {
      if (ms % 5 == 0) { o = nx; nx = anvil::headingLqr(0, 1.059f, 0, (float)r.th, (float)r.w); }
      r.move(o.left, o.right, 0);
      if (std::fabs(r.th-1.059) > 0.0873) last = ms;
      pk = std::max(pk, r.th-1.059);
    }
    worst = std::max(worst, last); over = std::max(over, pk*57.3);
  }
  std::printf("LQR 60.7 deg turn, 12 mass/grip cases: within 5 deg after %d ms worst, overshoot %.1f deg worst\n", worst, over);
  if (worst > 700) ok = false;
  std::puts(ok ? "PASS" : "FAIL");
  return ok ? 0 : 1;
}
