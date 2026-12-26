#ifndef ANVIL_BRAIN_H
#define ANVIL_BRAIN_H
// Match strategy with memory. No Arduino calls, so it also runs in PC tests.
// It outputs a drive voltage and a heading target; heading_lqr.h does the rest.
#include <stdint.h>

namespace anvil {

// true = opponent seen / white line seen
struct Inputs {
  bool irFront, irLeft, irRight;
  bool edgeFrontLeft, edgeFrontRight, edgeRearLeft, edgeRearRight;
};

enum Mode : uint8_t { M_SEARCH, M_ADVANCE, M_ALIGN, M_ATTACK,
                      M_BACK_OFF, M_BRAKE, M_MOVE_FORWARD, M_ESCAPE_TURN, M_LIFTED };

// steerLimit: most volts the heading controller may use. Low while escaping the
// line, so that stopping a spin cannot starve the drive.
struct Target { float driveVolts, heading, rate, steerLimit; Mode mode; };

class Brain {
 public:
  // --- Tuning -------------------------------------------------------------
  static constexpr float SIDE_ANGLE   = 1.059f;  // MZ80 direction from CAD, rad
  static constexpr float SEARCH_RATE  = 4.0f;    // rad/s
  static constexpr float ADVANCE_V    = 4.0f;
  static constexpr float CHARGE_V     = 5.0f;    // before contact: can still stop
  static constexpr float PUSH_V       = 11.0f;   // once the opponent stays in front
  static constexpr float ESCAPE_V     = 6.0f;
  static constexpr float BRAKE_V      = 2.0f;
  static constexpr float ESCAPE_STEER_V = 4.0f;
  static constexpr float FULL_STEER_V = 11.0f;
  static const uint16_t SPIN_MS = 1700, ADVANCE_MS = 350, PUSH_AFTER_MS = 700,
                        RAMP_MS = 300, LOST_MS = 120, BACK_MS = 140, BACK_MAX_MS = 700, BRAKE_MS = 160,
                        FORWARD_MS = 220, ALIGN_MS = 500, TURN_MS = 700;

  void start(float heading, uint32_t now) {
    side_ = 1; enter(M_SEARCH, now); ref_ = heading; last_ = now;
  }

  Target step(const Inputs& s, float heading, uint32_t now) {
    const float dt = (now - last_) * 0.001f;
    last_ = now;
    const bool front = s.edgeFrontLeft || s.edgeFrontRight;
    const bool rear = s.edgeRearLeft || s.edgeRearRight;
    const uint32_t age = now - since_;
    if (s.irLeft != s.irRight) side_ = s.irLeft ? 1 : -1;

    // 1. The white line always wins.
    if (front && rear) {
      const bool l = s.edgeFrontLeft && s.edgeRearLeft;
      const bool r = s.edgeFrontRight && s.edgeRearRight;
      if (l != r) {  // line runs along one side: turn away from it
        if (mode_ != M_ESCAPE_TURN) escapeTurn(heading + (l ? -1.6f : 1.6f), now);
        return {3.0f, ref_, 0, FULL_STEER_V, mode_};
      }
      ref_ = heading;
      enter(M_LIFTED, now);
      return {0, ref_, 0, FULL_STEER_V, mode_};
    }
    if (front) lineSeen_ = now;
    if (front && mode_ != M_BACK_OFF) {
      ref_ = heading;
      if (s.edgeFrontLeft != s.edgeFrontRight) turn_ = s.edgeFrontLeft ? -2.1f : 2.1f;
      else turn_ = side_ * 2.6f;
      enter(M_BACK_OFF, now);
      return {-ESCAPE_V, ref_, 0, ESCAPE_STEER_V, mode_};
    }
    if (rear && mode_ != M_MOVE_FORWARD && mode_ != M_BACK_OFF) {
      ref_ = heading;
      enter(M_MOVE_FORWARD, now);
      return {ESCAPE_V, ref_, 0, ESCAPE_STEER_V, mode_};
    }

    // 2. Finish an escape even after the line is no longer visible.
    switch (mode_) {
      case M_BACK_OFF:
        // Reverse until BACK_MS after the front sensors last saw the line.
        if (!rear && age < BACK_MAX_MS && now - lineSeen_ < BACK_MS) return {-ESCAPE_V, ref_, 0, ESCAPE_STEER_V, mode_};
        enter(M_BRAKE, now);
        return {BRAKE_V, ref_, 0, ESCAPE_STEER_V, mode_};
      // Stop rolling first. A hard turn slips the tyres, so the robot would keep
      // coasting backwards, and after turning round that means out of the ring.
      case M_BRAKE:
        if (age < BRAKE_MS) return {BRAKE_V, ref_, 0, ESCAPE_STEER_V, mode_};
        escapeTurn(ref_ + turn_, now);
        return {0, ref_, 0, FULL_STEER_V, mode_};
      case M_MOVE_FORWARD:
        if (age < FORWARD_MS) return {ESCAPE_V, ref_, 0, ESCAPE_STEER_V, mode_};
        break;
      case M_ESCAPE_TURN:
        if (!s.irFront && age < TURN_MS && away(heading) > 0.25f)
          return {0, ref_, 0, FULL_STEER_V, mode_};
        break;
      default: break;
    }

    // 3. Opponent ahead: approach at a stoppable speed, then push hard.
    if (s.irFront) {
      if (mode_ != M_ATTACK) { ref_ = heading; enter(M_ATTACK, now); }
      seen_ = now;
    }
    if (mode_ == M_ATTACK) {
      if (now - seen_ < LOST_MS) {
        const uint32_t a = now - since_;
        float v = CHARGE_V;
        if (a > PUSH_AFTER_MS) {
          const uint32_t x = a - PUSH_AFTER_MS;
          v = x >= RAMP_MS ? PUSH_V : CHARGE_V + (PUSH_V - CHARGE_V) * x / RAMP_MS;
        }
        return {v, ref_, 0, FULL_STEER_V, mode_};
      }
      ref_ = heading; enter(M_SEARCH, now);
    }

    // 4. Opponent at a side: LQR turns by that sensor's mounting angle.
    if (mode_ == M_ALIGN && age < ALIGN_MS && away(heading) > 0.10f)
      return {0, ref_, 0, FULL_STEER_V, mode_};
    if (s.irLeft || s.irRight) {
      ref_ = heading + side_ * SIDE_ANGLE;
      enter(M_ALIGN, now);
      return {0, ref_, 0, FULL_STEER_V, mode_};
    }

    // 5. Search: one spin towards the last known side, then move and repeat.
    if (mode_ == M_ADVANCE && now - since_ < ADVANCE_MS)
      return {ADVANCE_V, ref_, 0, FULL_STEER_V, mode_};
    if (mode_ == M_SEARCH && now - since_ >= SPIN_MS) {
      ref_ = heading; enter(M_ADVANCE, now);
      return {ADVANCE_V, ref_, 0, FULL_STEER_V, mode_};
    }
    if (mode_ != M_SEARCH) { ref_ = heading; enter(M_SEARCH, now); }
    ref_ += side_ * SEARCH_RATE * dt;
    if (ref_ > heading + 0.35f) ref_ = heading + 0.35f;  // no wind-up if blocked
    if (ref_ < heading - 0.35f) ref_ = heading - 0.35f;
    return {0, ref_, side_ * SEARCH_RATE, FULL_STEER_V, mode_};
  }

 private:
  void enter(Mode m, uint32_t now) { mode_ = m; since_ = now; }
  void escapeTurn(float h, uint32_t now) { ref_ = h; enter(M_ESCAPE_TURN, now); }
  float away(float h) const { return ref_ > h ? ref_ - h : h - ref_; }

  Mode mode_ = M_SEARCH;
  uint32_t since_ = 0, seen_ = 0, last_ = 0, lineSeen_ = 0;
  float ref_ = 0, turn_ = 0;
  int8_t side_ = 1;
};

}  // namespace anvil
#endif
