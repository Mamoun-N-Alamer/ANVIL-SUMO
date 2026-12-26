#ifndef ANVIL_HEADING_LQR_H
#define ANVIL_HEADING_LQR_H
// Heading control, u = K * (reference - state). Gains: control/lqr_heading.m
namespace anvil {

const float K_HEADING = 31.21f;  // V per rad
const float K_RATE    = 2.341f;  // V per rad/s
const float MAX_VOLTS = 11.0f;   // 3S battery under load

inline float clampf(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

struct Wheels { float left, right; };  // motor volts, positive = forward

// Angles in rad, positive = left (counter-clockwise).
// Turning has priority: forward drive only gets the voltage that is left over.
inline Wheels headingLqr(float driveVolts, float refHeading, float refRate,
                         float heading, float rate,
                         float steerLimit = MAX_VOLTS) {
  const float u = clampf(K_HEADING * (refHeading - heading) +
                         K_RATE * (refRate - rate), -steerLimit, steerLimit);
  const float room = MAX_VOLTS - (u < 0 ? -u : u);
  const float d = clampf(driveVolts, -room, room);
  return {d - u, d + u};
}

}  // namespace anvil
#endif
