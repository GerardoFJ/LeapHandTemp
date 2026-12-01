#pragma once
#include "feedback/feedback.hpp"
#include "iklib/iklib.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

// The live table: every hand's finger angles, and its feedback when there is
// one. Redrawn in place (ANSI cursor-up), so nothing else may print meanwhile.
class LiveTable {
 public:
  // feedback: nullptr when the program renders none.
  void draw(const std::vector<Hand>& hands, const GloveFeedback* feedback) {
    constexpr double kDeg = 180.0 / 3.14159265358979323846;
    if (lines_ > 0) {
      printf("\033[%dA", lines_);
    }
    lines_ = 0;

    printf("  hand finger    MCP   PIP   DIP   ADD [deg]%s\n",
           feedback != nullptr ? "   force   tactor  brake" : "   joint rotation [deg]");
    lines_++;
    for (const Hand& hand : hands) {
      const HandFeedback* fb = feedback != nullptr ? feedback->forHand(hand.device.letter) : nullptr;
      for (unsigned int finger = 0; finger < F_LAST; finger++) {
        const FingerData& f = hand.fingers[finger];
        if (f.has_angles) {
          printf("  %c    %-7s %5.0f %5.0f %5.0f %5.0f      ", hand.device.letter,
                 FINGER_NAMES[finger], f.joint_rad[FJ_JOINT1] * kDeg, f.joint_rad[FJ_JOINT2] * kDeg,
                 f.joint_rad[FJ_JOINT3] * kDeg, f.adduction_rad * kDeg);
        } else {
          printf("  %c    %-7s    --    --    --    --      ", hand.device.letter,
                 FINGER_NAMES[finger]);
        }
        if (fb != nullptr) {
          printf("%5.2f N   %3.0f %%   %s", fb->force[finger], fb->level[finger] * 100.0f,
                 fb->engaged[finger] ? "ON " : " - ");
        } else if (feedback == nullptr && f.has_orientations) {
          // Total rotation per joint, rest pose included: only a liveness cue.
          for (const Quaternion& q : f.orientations) {
            printf("  %4.0f", 2.0 * std::acos(std::min(1.0f, std::fabs(q.w_))) * kDeg);
          }
        } else if (feedback == nullptr) {
          printf("    --    --    --");
        }
        printf("   \n");
        lines_++;
      }

      printf("  %c    sent %-8lu mocap fail %-5d ik fail %-5d", hand.device.letter, hand.seq,
             hand.frame_failures, hand.ik_failures);
      if (fb != nullptr) {
        if (fb->fresh) {
          printf(" feedback %3.0f/s                    ", fb->rate_hz);
        } else {
          printf(" NO FEEDBACK -- released             ");
        }
      }
      printf("\n");
      lines_++;
    }
    if (feedback != nullptr) {
      printf("  render %s   bad packets %d   other hand %d          \n",
             feedback->renderOk() ? "ok" : "FAILED", feedback->badPackets(), feedback->otherHand());
      lines_++;
    }
    fflush(stdout);
  }

 private:
  int lines_ = 0;  // printed last time, to move back up over
};
