// ik_stream_feedback: ik_stream with the loop closed. Streams one or both
// gloves' finger joints, and renders fingertip forces received back on the
// gloves: fingertip tactors in proportion to the force, and the brakes once a
// finger presses hard (see libs/feedback/feedback.hpp).
//
//   gloves -> MocapSystem -> hand IK -> H2,L / H2,R    --UDP stream.port-->    haptx_bridge (ROS 2), ...
//   gloves <- tactors + brakes <- GFT/LFT,L / GFT/LFT,R <--UDP feedback.port--
//
// Options: --help. Settings come from the code's defaults, then the YAML file
// (-c), then the command line:
//   ik_stream_feedback -c /workspace/config/ik_stream_feedback.yaml --haptx.hand right
//   ik_stream_feedback --list            each glove's fingertip tactors and brakes
//
// Stop it with Ctrl-C in an attached terminal, so it releases the gloves on the
// way out; without forces for feedback.timeout_ms they release by themselves.

#include "display/display.hpp"
#include "feedback/feedback.hpp"
#include "haptx/haptx.hpp"
#include "iklib/iklib.hpp"
#include "options/options.hpp"
#include "stream/stream.hpp"
#include "timing/timing.hpp"
#include "udp/udp.hpp"

int main(int argc, char** argv) {
  // Options Declaration
  Options opts("ik_stream_feedback");
  HaptXConfig haptx_config;
  IKConfig ik_config;
  ProfileConfig profile_config;
  StreamConfig stream_config;
  FeedbackConfig feedback_config;
  bool list = false;
  haptx_config.register_options(opts);
  ik_config.register_options(opts);
  profile_config.register_options(opts);
  stream_config.register_options(opts);
  feedback_config.register_options(opts);
  opts.flag("list", list, "Print each glove's fingertip tactors and brakes, then exit");
  opts.parse(argc, argv);
  if (haptx_config.process_options() || ik_config.process_options() ||
      profile_config.process_options() || stream_config.process_options() ||
      feedback_config.process_options()) {
    return 1;
  }

  stopOnCtrlC();
  printf("\nHAPTX IK STREAM + FEEDBACK\n");
  printf("==========================\n");
  fflush(stdout);

  // HaptX: Airpack -> gloves -> profile. From here on, exit only with exitNow().
  HaptxSystem haptx_system;
  const std::shared_ptr<Airpack> airpack = findAirpack(haptx_system);
  if (airpack == nullptr) {
    exitNow(1);
  }
  std::vector<GloveDevice> gloves;
  if (!findGloves(*airpack, haptx_config.sides, &gloves)) {
    exitNow(1);
  }
  if (list) {
    for (const GloveDevice& glove : gloves) {
      printf("%s glove:\n", sideName(glove.side));
      listActuators(*glove.peripheral, glove.side);
    }
    exitNow(0);
  }
  if (!initGloves(&gloves)) {
    exitNow(1);
  }
  std::vector<Hand> hands = handsFrom(gloves);
  UserProfile profile;
  if (!loadUserProfile(profile_config, &profile)) {
    exitNow(1);
  }

  UdpSender sender;
  if (!sender.open(stream_config.host, stream_config.port)) {
    exitNow(1);
  }
  GloveFeedback feedback;
  if (feedback_config.enabled && !feedback.open(feedback_config, airpack, hands)) {
    exitNow(1);
  }
  printf("Streaming %zu glove(s) to %s:%d at %.0f Hz, IK %s.\n", hands.size(),
         stream_config.host.c_str(), stream_config.port, stream_config.rate_hz,
         ik_config.name().c_str());
  feedback_config.print();
  printf("Ctrl-C to stop.\n\n");
  fflush(stdout);
  if (!stream_config.table) {
    printSdkLog();
  }

  const Clock::time_point start = Clock::now();
  RateLimiter rate(stream_config.rate_hz);
  Every table_every(0.1);
  LiveTable table;
  while (keepRunning()) {
    for (Hand& hand : hands) {
      solveHand(hand, ik_config, profile);
      sendHandFrame(sender, hand, millisecondsSince(start));
    }
    if (feedback_config.enabled) {
      feedback.update();
    }
    if (stream_config.table && table_every.due()) {
      table.draw(hands, feedback_config.enabled ? &feedback : nullptr);
    }
    rate.sleep();
  }

  printf("\nStopping.\n");
  if (feedback_config.enabled) {
    feedback.release();
    printf("Tactors deflated, brakes released.\n");
  }
  exitNow(0);
}
