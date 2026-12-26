// Exhaustively test all 128 detection combinations and both calibration states.
#include "../anvil_nano/strategy.h"
#include <cassert>
#include <iostream>

int main() {
  for (unsigned mask = 0; mask < 128; ++mask) {
    anvil::Inputs x = {true, bool(mask & 1), bool(mask & 2), bool(mask & 4),
                       bool(mask & 8), bool(mask & 16), bool(mask & 32), bool(mask & 64)};
    const bool f = x.edgeFrontLeft || x.edgeFrontRight;
    const bool r = x.edgeRearLeft || x.edgeRearRight;
    const anvil::Command c = anvil::chooseCommand(x);
    if (f && r) {
      assert(c.state == anvil::EDGE_STOP && c.linearMmPerS == 0 && c.yawMradPerS == 0);
    } else if (f) {
      assert(c.state == anvil::AVOID_FRONT && c.linearMmPerS == -200);
      assert(c.yawMradPerS == (x.edgeFrontLeft ? -1800 : 1800));
    } else if (r) {
      assert(c.state == anvil::AVOID_REAR && c.linearMmPerS == 200);
      assert(c.yawMradPerS == (x.edgeRearLeft ? -1800 : 1800));
    } else if (x.irFront) {
      assert(c.state == anvil::PUSH && c.linearMmPerS == 380 && c.yawMradPerS == 0);
    } else if (x.irLeft || x.irRight) {
      assert(c.state == anvil::ALIGN && c.linearMmPerS == 0);
      assert(c.yawMradPerS == (x.irLeft ? 1800 : -1800));
    } else {
      assert(c.state == anvil::SEARCH && c.linearMmPerS == 50 && c.yawMradPerS == 1200);
    }
    x.valid = false;
    const anvil::Command stopped = anvil::chooseCommand(x);
    assert(stopped.state == anvil::WAIT_SENSORS && stopped.linearMmPerS == 0 &&
           stopped.yawMradPerS == 0);
  }
  std::cout << "PASS: all 256 calibrated/uncalibrated input cases\n";
}
