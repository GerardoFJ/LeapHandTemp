#pragma once
#include "haptx/haptx.hpp"
#include "iklib/iklib.hpp"
#include "options/options.hpp"
#include "timing/timing.hpp"
#include "udp/udp.hpp"

#include <HaptxApi/direct_pneumatic_calculator.h>
#include <HaptxApi/force_actuator.h>
#include <HaptxApi/haptic_frame.h>
#include <HaptxApi/pneumatic_frame.h>
#include <HaptxApi/tactor.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <thread>
#include <vector>

// Renders fingertip forces on the gloves. They arrive on feedback.port, one
// datagram per reading and glove, in either of two forms:
//   GFT,<hand L|R>,<seq>,<thumb>,<index>,<middle>,<ring>,<pinky>   [N]  one per glove finger
//                                                                     (haptx_bridge, ROS 2)
//   LFT,<hand L|R>,<seq>,<thumb>,<index>,<middle>,<ring>           [N]  a four-finger robot hand
//       whose ring finger follows your pinky: that force goes to the pinky, and to the ring
//       as well (it closes with the pinky) unless ring is false
// Per glove finger, from its force F:
//   tactors  the fingertip (*_DISTAL) tactors rise from their minimum height at
//            touch_n to tactor_scale x their maximum at full_n, linearly
//   brake    engages at engage_n, releases below release_n (after min_hold_ms)
// No forces for timeout_ms (the sender stopped or crashed): every tactor
// deflates and every brake releases, so no finger stays locked.

constexpr int LEAP_FINGERS = 4;  // thumb, index, middle, ring

struct FeedbackConfig {
  bool enabled = true;
  int port = 9873;
  int timeout_ms = 300;
  bool tactors = true;
  bool brakes = true;
  float touch_n = 0.3f;
  float full_n = 2.5f;
  float tactor_scale = 1.0f;
  float engage_n = 1.5f;
  float release_n = 0.8f;
  int min_hold_ms = 120;
  bool ring = true;

  void register_options(Options& o) {
    o.add("feedback.enabled", enabled, "Render the LEAP forces on the gloves (false: only stream)");
    o.add("feedback.port", port, "UDP port the forces arrive on");
    o.add("feedback.timeout_ms", timeout_ms, "Release everything after this long without forces [ms]");
    o.add("feedback.tactors", tactors, "Raise the fingertip tactors with the force");
    o.add("feedback.brakes", brakes, "Engage a finger's brake on a hard press");
    o.add("feedback.touch_n", touch_n, "Force where the fingertip tactors start to rise [N]");
    o.add("feedback.full_n", full_n, "Force that raises them to tactor_scale [N]");
    o.add("feedback.tactor_scale", tactor_scale, "Tactor height at full_n, fraction of its maximum (0-1]");
    o.add("feedback.engage_n", engage_n, "Force that engages a finger's brake [N]");
    o.add("feedback.release_n", release_n, "Force below which the brake releases [N]");
    o.add("feedback.min_hold_ms", min_hold_ms, "Shortest time a brake stays engaged [ms]");
    o.add("feedback.ring", ring, "LFT forces: give the glove's ring finger the pinky's force too");
  }

  int process_options() {
    if (port <= 0 || port > 65535) {
      printf("feedback.port must be 1-65535, got %d.\n", port);
      return 1;
    }
    if (touch_n < 0.0f || full_n <= touch_n) {
      printf("Want 0 <= feedback.touch_n < feedback.full_n.\n");
      return 1;
    }
    if (tactor_scale <= 0.0f || tactor_scale > 1.0f) {
      printf("feedback.tactor_scale must be in (0, 1].\n");
      return 1;
    }
    if (release_n < 0.0f || engage_n <= release_n) {
      printf("Want 0 <= feedback.release_n < feedback.engage_n.\n");
      return 1;
    }
    if (timeout_ms <= 0 || min_hold_ms < 0) {
      printf("feedback.timeout_ms must be positive and feedback.min_hold_ms not negative.\n");
      return 1;
    }
    if (!tactors && !brakes) {
      enabled = false;  // nothing left to actuate
    }
    return 0;
  }

  void print() const {
    if (!enabled) {
      printf("No feedback: nothing on the gloves is actuated.\n");
      return;
    }
    printf("Fingertip forces (GFT / LFT) on UDP %d.\n", port);
    if (tactors) {
      printf("  tactors: %.2f N -> nothing, %.2f N -> %.0f%% of full height\n", touch_n, full_n,
             tactor_scale * 100.0f);
    }
    if (brakes) {
      printf("  brakes:  engage at %.2f N, release below %.2f N, hold at least %d ms\n", engage_n,
             release_n, min_hold_ms);
    }
  }
};

// ---------------------------------------------------------------------------
// The glove's actuators
// ---------------------------------------------------------------------------

// One fingertip tactor and its height range.
struct TipTactor {
  int id = 0;
  float min_m = 0.0f;
  float max_m = 0.0f;
};

// One of the glove's ForceActuators and the fingers it holds back, read from
// its restrictions (the body parts it resists).
struct Brake {
  int id = 0;
  std::array<bool, F_LAST> fingers = {};
};

inline CoverageRegion fingertipRegion(RelativeDirection side, unsigned int finger) {
  static const CoverageRegion kRight[F_LAST] = {
      CoverageRegion::RIGHT_THUMB_DISTAL, CoverageRegion::RIGHT_INDEX_DISTAL,
      CoverageRegion::RIGHT_MIDDLE_DISTAL, CoverageRegion::RIGHT_RING_DISTAL,
      CoverageRegion::RIGHT_PINKY_DISTAL};
  static const CoverageRegion kLeft[F_LAST] = {
      CoverageRegion::LEFT_THUMB_DISTAL, CoverageRegion::LEFT_INDEX_DISTAL,
      CoverageRegion::LEFT_MIDDLE_DISTAL, CoverageRegion::LEFT_RING_DISTAL,
      CoverageRegion::LEFT_PINKY_DISTAL};
  return side == RD_RIGHT ? kRight[finger] : kLeft[finger];
}

inline std::array<std::vector<TipTactor>, F_LAST> mapFingertips(const Peripheral& peripheral,
                                                                RelativeDirection side) {
  std::array<std::vector<TipTactor>, F_LAST> tips;
  for (unsigned int finger = 0; finger < F_LAST; finger++) {
    const HaptxName region = getName(fingertipRegion(side, finger));
    for (const Tactor& tactor : peripheral.tactors) {
      if (tactor.isEnabled() && tactor.coverage_region == region) {
        tips[finger].push_back({tactor.getId(), tactor.getMinHeightM(), tactor.getMaxHeightM()});
      }
    }
  }
  return tips;
}

inline std::vector<Brake> mapBrakes(const Peripheral& peripheral) {
  std::vector<Brake> brakes;
  for (const ForceActuator& actuator : peripheral.force_actuators) {
    if (!actuator.isEnabled()) {
      continue;
    }
    Brake brake;
    brake.id = actuator.getId();
    for (const auto& restriction : actuator.getRestrictions()) {
      const Finger finger = getFinger(restriction.first);
      if (finger < F_LAST) {
        brake.fingers[finger] = true;
      }
    }
    brakes.push_back(brake);
  }
  return brakes;
}

// Prints a glove's fingertip tactors and brakes.
inline void listActuators(const Peripheral& peripheral, RelativeDirection side) {
  const auto tips = mapFingertips(peripheral, side);
  printf("  fingertip tactors:");
  for (unsigned int finger = 0; finger < F_LAST; finger++) {
    printf("  %s %d", FINGER_NAMES[finger], static_cast<int>(tips[finger].size()));
  }
  for (const auto& tip : tips) {
    if (!tip.empty()) {
      printf("   (height %.1f-%.1f mm)", tip.front().min_m * 1000.0f, tip.front().max_m * 1000.0f);
      break;
    }
  }
  printf("\n  brakes:");
  const std::vector<Brake> brakes = mapBrakes(peripheral);
  if (brakes.empty()) {
    printf(" none enabled");
  }
  for (const Brake& brake : brakes) {
    printf("  [id %d:", brake.id);
    for (unsigned int finger = 0; finger < F_LAST; finger++) {
      if (brake.fingers[finger]) {
        printf(" %s", FINGER_NAMES[finger]);
      }
    }
    printf("]");
  }
  printf("\n");
}

// ---------------------------------------------------------------------------
// The forces
// ---------------------------------------------------------------------------

// Parses a GFT or LFT message (see the top of this file) into one force per
// glove finger. ring: LFT only, the ring finger also gets the pinky's force.
inline bool parseForces(const char* text, bool ring, char* letter,
                        std::array<float, F_LAST>* forces) {
  const bool per_glove_finger = std::strncmp(text, "GFT,", 4) == 0;
  if (!per_glove_finger && std::strncmp(text, "LFT,", 4) != 0) {
    return false;
  }
  if (text[4] == '\0' || text[5] != ',') {
    return false;
  }
  *letter = text[4];
  char* end = nullptr;
  const unsigned long seq = std::strtoul(text + 6, &end, 10);
  (void)seq;
  if (end == text + 6) {
    return false;
  }

  float values[F_LAST] = {};
  const int count = per_glove_finger ? F_LAST : LEAP_FINGERS;
  const char* p = end;
  for (int i = 0; i < count; i++) {
    if (*p != ',') {
      return false;
    }
    values[i] = std::strtof(p + 1, &end);
    if (end == p + 1) {
      return false;
    }
    p = end;
  }

  if (per_glove_finger) {
    std::copy(values, values + F_LAST, forces->begin());
  } else {
    (*forces)[F_THUMB] = values[0];
    (*forces)[F_INDEX] = values[1];
    (*forces)[F_MIDDLE] = values[2];
    (*forces)[F_PINKY] = values[3];  // the robot's ring finger follows your pinky
    (*forces)[F_RING] = ring ? values[3] : 0.0f;
  }
  return true;
}

// What one glove renders, and the forces it comes from.
struct HandFeedback {
  char letter = 'L';
  std::shared_ptr<Glove> glove;
  std::array<std::vector<TipTactor>, F_LAST> tips;
  std::vector<Brake> brakes;

  std::array<float, F_LAST> received_force = {};    // N per glove finger, newest message
  Clock::time_point last_received = {};
  unsigned long received = 0;
  unsigned long received_then = 0;
  float rate_hz = 0.0f;
  bool fresh = false;                               // forces newer than timeout_ms

  std::array<float, F_LAST> force = {};             // N per glove finger
  std::array<float, F_LAST> level = {};             // tactor height 0..1, scale included
  std::array<bool, F_LAST> engaged = {};
  std::array<Clock::time_point, F_LAST> engaged_since = {};
};

// Receives the forces of every hand and renders them on the gloves.
class GloveFeedback {
 public:
  // Maps each glove's fingertip tactors and brakes, listens for the forces, and
  // renders a first frame with everything released.
  bool open(const FeedbackConfig& config, std::shared_ptr<Airpack> airpack,
            const std::vector<Hand>& hands) {
    config_ = config;
    airpack_ = std::move(airpack);
    const Clock::time_point now = Clock::now();
    for (const Hand& hand : hands) {
      HandFeedback h;
      h.letter = hand.device.letter;
      h.glove = hand.device.glove;
      h.tips = mapFingertips(*h.glove, hand.device.side);
      h.brakes = mapBrakes(*h.glove);
      h.last_received = now - std::chrono::hours(1);
      size_t tips = 0;
      for (const auto& tip : h.tips) {
        tips += tip.size();
      }
      if (config_.tactors && tips == 0) {
        printf("The %s glove reports no fingertip tactors.\n", sideName(hand.device.side));
      }
      if (config_.brakes && h.brakes.empty()) {
        printf("The %s glove reports no enabled brakes.\n", sideName(hand.device.side));
      }
      hands_.push_back(std::move(h));
    }
    if (!receiver_.open(config_.port)) {
      return false;
    }
    last_rate_ = now;
    render_ok_ = render();
    return true;
  }

  // Takes the newest forces and renders them. Call once per loop.
  void update(Clock::time_point now = Clock::now()) {
    receive(now);
    for (HandFeedback& h : hands_) {
      apply(h, now);
    }
    if (secondsSince(last_rate_, now) >= 1.0) {
      const double seconds = secondsSince(last_rate_, now);
      for (HandFeedback& h : hands_) {
        h.rate_hz = static_cast<float>((h.received - h.received_then) / seconds);
        h.received_then = h.received;
      }
      last_rate_ = now;
    }
    render_ok_ = render();
  }

  // Deflates every tactor and releases every brake: a few frames over ~0.3 s,
  // so the Airpack surely has one before the process ends.
  void release() {
    for (HandFeedback& h : hands_) {
      h.level = {};
      h.engaged = {};
    }
    for (int i = 0; i < 15; i++) {
      render();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }

  const HandFeedback* forHand(char letter) const {
    for (const HandFeedback& h : hands_) {
      if (h.letter == letter) {
        return &h;
      }
    }
    return nullptr;
  }

  bool renderOk() const { return render_ok_; }
  int badPackets() const { return bad_; }
  int otherHand() const { return other_hand_; }

 private:
  // Drains the socket; each reading goes to the hand with its letter.
  void receive(Clock::time_point now) {
    while (const char* text = receiver_.receive()) {
      char letter = 0;
      std::array<float, F_LAST> forces = {};
      if (!parseForces(text, config_.ring, &letter, &forces)) {
        bad_++;
        continue;
      }
      HandFeedback* hand = nullptr;
      for (HandFeedback& h : hands_) {
        if (h.letter == letter) {
          hand = &h;
        }
      }
      if (hand == nullptr) {
        other_hand_++;  // forces for a glove that is not in use
        continue;
      }
      for (float& f : forces) {
        f = std::isfinite(f) ? std::max(0.0f, std::min(50.0f, f)) : 0.0f;
      }
      hand->received_force = forces;
      hand->last_received = now;
      hand->received++;
    }
  }

  // Forces -> tactor levels and brake states for one glove.
  void apply(HandFeedback& h, Clock::time_point now) {
    h.fresh = now - h.last_received <= std::chrono::milliseconds(config_.timeout_ms);
    h.force = {};
    if (h.fresh) {
      h.force = h.received_force;
    }
    const auto min_hold = std::chrono::milliseconds(config_.min_hold_ms);
    for (unsigned int finger = 0; finger < F_LAST; finger++) {
      const float f = h.force[finger];
      const float ramp = (f - config_.touch_n) / (config_.full_n - config_.touch_n);
      h.level[finger] =
          config_.tactors ? config_.tactor_scale * std::max(0.0f, std::min(1.0f, ramp)) : 0.0f;

      if (!config_.brakes || !h.fresh) {
        h.engaged[finger] = false;  // no word from the LEAP: never leave a finger locked
      } else if (!h.engaged[finger] && f >= config_.engage_n) {
        h.engaged[finger] = true;
        h.engaged_since[finger] = now;
      } else if (h.engaged[finger] && f < config_.release_n &&
                 now - h.engaged_since[finger] >= min_hold) {
        h.engaged[finger] = false;
      }
    }
  }

  // One frame for every glove: each tactor at its height (the fingertips from
  // the force, the rest at their minimum) and each brake ENGAGED or DISENGAGED,
  // so the frame fully describes the hardware and nothing stays inflated or
  // locked by omission.
  bool render() {
    PneumaticFrame pneumatic_frame;
    for (const HandFeedback& h : hands_) {
      HapticFrame haptic_frame;
      for (const Tactor& tactor : h.glove->tactors) {
        haptic_frame.tactor_heights_m[tactor.getId()] = tactor.getMinHeightM();
      }
      for (unsigned int finger = 0; finger < F_LAST; finger++) {
        for (const TipTactor& tip : h.tips[finger]) {
          haptic_frame.tactor_heights_m[tip.id] = tip.min_m + h.level[finger] * (tip.max_m - tip.min_m);
        }
      }
      for (const ForceActuator& actuator : h.glove->force_actuators) {
        haptic_frame.force_actuator_states[actuator.getId()] = PassiveForceActuator::State::DISENGAGED;
      }
      for (const Brake& brake : h.brakes) {
        for (unsigned int finger = 0; finger < F_LAST; finger++) {
          if (brake.fingers[finger] && h.engaged[finger]) {
            haptic_frame.force_actuator_states[brake.id] = PassiveForceActuator::State::ENGAGED;
          }
        }
      }
      if (!DirectPneumaticCalculator::addToPneumaticFrame(*h.glove, haptic_frame, *airpack_,
                                                          &pneumatic_frame)) {
        return false;
      }
    }
    if (auto ret = airpack_->render(pneumatic_frame); !ret) {
      return false;
    }
    return true;
  }

  FeedbackConfig config_;
  std::shared_ptr<Airpack> airpack_;
  std::vector<HandFeedback> hands_;
  UdpReceiver receiver_;
  Clock::time_point last_rate_ = {};
  bool render_ok_ = true;
  int bad_ = 0;
  int other_hand_ = 0;
};
