#ifndef ANVIL_STRATEGY_H
#define ANVIL_STRATEGY_H

#include <stdint.h>

namespace anvil {

// Hardware- and ROS-independent inputs. Each IR flag means an opponent was
// detected; each edge flag means the white boundary was detected.
struct Inputs {
  bool valid;
  bool irFront, irLeft, irRight;
  bool edgeFrontLeft, edgeFrontRight, edgeRearLeft, edgeRearRight;
};

enum State : uint8_t {
  WAIT_SENSORS, EDGE_STOP, AVOID_FRONT, AVOID_REAR, PUSH, ALIGN, SEARCH
};

struct Command {
  int16_t linearMmPerS;
  int16_t yawMradPerS;
  State state;
};

// Native AVR-friendly C++. Integer units match the simulation's SI commands
// after conversion. These are intended motion targets, not motor PWM values.
// When both side IRs detect, use a deterministic left tie-break (binary IR
// outputs cannot distinguish which opponent is closer).
inline Command chooseCommand(const Inputs& s) {
  if (!s.valid) return {0, 0, WAIT_SENSORS};
  const bool front = s.edgeFrontLeft || s.edgeFrontRight;
  const bool rear = s.edgeRearLeft || s.edgeRearRight;
  if (front && rear) return {0, 0, EDGE_STOP};
  if (front)
    return {-200, static_cast<int16_t>(s.edgeFrontLeft ? -1800 : 1800), AVOID_FRONT};
  if (rear)
    return {200, static_cast<int16_t>(s.edgeRearLeft ? -1800 : 1800), AVOID_REAR};
  if (s.irFront) return {380, 0, PUSH};
  if (s.irLeft || s.irRight)
    return {0, static_cast<int16_t>(s.irLeft ? 1800 : -1800), ALIGN};
  return {50, 1200, SEARCH};
}

}  // namespace anvil
#endif
