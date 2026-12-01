#pragma once
#include "haptx/haptx.hpp"
#include "options/options.hpp"

#include <HaptxApi/alternate_hand_ik.h>
#include <HaptxApi/anim_frame.h>
#include <HaptxApi/default_hand_ik.h>
#include <HaptxApi/mocap_frame.h>
#include <HaptxApi/names.h>

#include <string>
#include <unordered_map>
#include <vector>

struct IKConfig {
  std::string ik_method = "alternate";
  bool legacy_blend = true;
  bool alternate = true;                    // from ik_method by process_options()
  AlternateHandIk::Config alternate_config; // the SDK's settings for AlternateHandIk

  void register_options(Options& o) {
    o.add("ik.method", ik_method, "IK mode ['default', 'alternate']");
    o.add("ik.legacy_blend", legacy_blend, "AlternateIK option for accurate position over natural");
  }

  int process_options() {
    if (ik_method == "alternate") {
      alternate = true;
    } else if (ik_method == "default") {
      alternate = false;
    } else {
      printf("IK method '%s' is not valid (alternate or default).\n", ik_method.c_str());
      return 1;
    }
    alternate_config.legacy_blend_enabled = legacy_blend;
    return 0;
  }

  std::string name() const {
    if (!alternate) {
      return "DefaultHandIk";
    }
    return legacy_blend ? "AlternateHandIk" : "AlternateHandIk, no legacy blend";
  }
};

// Finger names
inline const char* const FINGER_NAMES[F_LAST] = {"THUMB", "INDEX", "MIDDLE", "RING", "PINKY"};

// Structure to organize finger data
struct FingerData {
  bool has_angles = false;
  float joint_rad[FJ_LAST] = {0.0f, 0.0f, 0.0f};
  float adduction_rad = 0.0f;
  bool has_orientations = false;
  Quaternion orientations[FJ_LAST] = {Quaternion::identity(), Quaternion::identity(),
                                      Quaternion::identity()};
};

// Pulls one finger out of an AnimFrame.
inline FingerData fingerFrom(const AnimFrame& anim_frame, RelativeDirection handedness, Finger finger) {
  FingerData out;

  const auto angle_it = anim_frame.angles.find(finger);
  if (angle_it != anim_frame.angles.end() && angle_it->second.flexion.isValid()) {
    const FingerAngleFrame& frame = angle_it->second;
    out.has_angles = true;
    out.joint_rad[FJ_JOINT1] = frame.flexion.theta_mcp_rad;
    out.joint_rad[FJ_JOINT2] = frame.flexion.theta_pip_rad;
    out.joint_rad[FJ_JOINT3] = frame.flexion.theta_dip_rad;
    out.adduction_rad = frame.adduction.isValid() ? frame.adduction.angle_rad : 0.0f;
  }

  out.has_orientations = true;
  for (unsigned int joint = 0; joint < FJ_LAST; joint++) {
    const BodyPartJoint key =
        getBodyPartJoint(handedness, finger, static_cast<FingerJoint>(joint));
    const auto it = anim_frame.l_orientations.find(key);
    if (it == anim_frame.l_orientations.end()) {
      out.has_orientations = false;
      break;
    }
    out.orientations[joint] = it->second;
  }
  return out;
}

// One glove and everything its stream keeps between frames.
struct Hand {
  GloveDevice device;
  std::unordered_map<Finger, FingerAngleHint> hints;  // last solve, seeds the next one
  FingerData fingers[F_LAST];                         // the newest solve
  unsigned long seq = 0;                              // frames sent
  int ik_failures = 0;
  int frame_failures = 0;
};

inline std::vector<Hand> handsFrom(const std::vector<GloveDevice>& gloves) {
  std::vector<Hand> hands(gloves.size());
  for (size_t i = 0; i < gloves.size(); i++) {
    hands[i].device = gloves[i];
  }
  return hands;
}

// Reads the glove and solves the hand into hand.fingers. A failed read or solve
// (MOCAP_SOLVER_ERROR, MOCAP_BAD_SENSOR_DATA, NOT_READY are intermittent) is
// counted, and the fingers carry whatever the frame still has.
inline void solveHand(Hand& hand, const IKConfig& config, const UserProfile& profile) {
  (void)hand.device.mocap->update();
  MocapFrame mocap_frame;
  AnimFrame anim_frame;
  anim_frame.hints = hand.hints;
  if (hand.device.mocap->addToMocapFrame(&mocap_frame)) {
    const bool solved =
        config.alternate
            ? AlternateHandIk::addToAnimFrame(hand.device.glove, config.alternate_config,
                                              mocap_frame, profile, &anim_frame)
            : DefaultHandIk::addToAnimFrame(hand.device.glove, mocap_frame, profile, &anim_frame);
    if (solved) {
      hand.hints = anim_frame.hints;
    } else {
      hand.ik_failures++;
    }
  } else {
    hand.frame_failures++;
  }

  for (unsigned int finger = 0; finger < F_LAST; finger++) {
    hand.fingers[finger] = fingerFrom(anim_frame, hand.device.side, static_cast<Finger>(finger));
  }
}
