#pragma once
#include "iklib/iklib.hpp"
#include "options/options.hpp"
#include "udp/udp.hpp"

#include <cstdio>
#include <string>

// Where and how fast the hand frames go.
struct StreamConfig {
  std::string host = "127.0.0.1";
  int port = 9871;
  double rate_hz = 90.0;
  bool table = true;

  void register_options(Options& o) {
    o.add("stream.host", host, "Receiver host (where haptx_bridge runs)");
    o.add("stream.port", port, "Receiver UDP port");
    o.add("stream.rate", rate_hz, "Frames per second, per glove [Hz]");
    o.add("stream.table", table, "Live table in the terminal (false: the SDK log instead)");
  }

  int process_options() {
    if (port <= 0 || port > 65535) {
      printf("stream.port must be 1-65535, got %d.\n", port);
      return 1;
    }
    if (rate_hz <= 0.0 || rate_hz > 500.0) {
      printf("stream.rate must be in (0, 500], got %.1f.\n", rate_hz);
      return 1;
    }
    return 0;
  }
};

// One hand frame ("H2"), one UDP datagram per glove and frame:
//   H2,<hand L|R>,<seq>,<t_ms>,
//     then per finger (thumb, index, middle, ring, pinky):
//     <ang_ok>,<mcp>,<pip>,<dip>,<add>,<ori_ok>,<w,x,y,z joint1>,<joint2>,<joint3>
// Angles in radians; the orientations are the joints' local rotations.
inline std::string formatHandFrame(const Hand& hand, long long t_ms) {
  char buffer[2048];
  int length = snprintf(buffer, sizeof(buffer), "H2,%c,%lu,%lld", hand.device.letter, hand.seq, t_ms);
  for (const FingerData& f : hand.fingers) {
    length += snprintf(buffer + length, sizeof(buffer) - length, ",%d,%.4f,%.4f,%.4f,%.4f,%d",
                       f.has_angles ? 1 : 0, f.joint_rad[FJ_JOINT1], f.joint_rad[FJ_JOINT2],
                       f.joint_rad[FJ_JOINT3], f.adduction_rad, f.has_orientations ? 1 : 0);
    for (const Quaternion& q : f.orientations) {
      length += snprintf(buffer + length, sizeof(buffer) - length, ",%.5f,%.5f,%.5f,%.5f", q.w_,
                         q.x_, q.y_, q.z_);
    }
  }
  return std::string(buffer, static_cast<size_t>(length));
}

inline void sendHandFrame(UdpSender& sender, Hand& hand, long long t_ms) {
  sender.send(formatHandFrame(hand, t_ms));
  hand.seq++;
}
