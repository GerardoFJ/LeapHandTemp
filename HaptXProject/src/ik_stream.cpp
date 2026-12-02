// ik_stream: streams one or both gloves' finger joints (HaptX hand IK) over
// UDP. Nothing on the gloves is actuated.
//
//   gloves -> MocapSystem -> hand IK -> H2,L / H2,R  --UDP stream.port-->  haptx_bridge (ROS 2), ...
//
// Options: --help. Settings come from the code's defaults, then the YAML file
// (-c), then the command line:
//   ik_stream -c /workspace/config/ik_stream.yaml --haptx.hand right

#include "display/display.hpp"
#include "haptx/haptx.hpp"
#include "iklib/iklib.hpp"
#include "options/options.hpp"
#include "stream/stream.hpp"
#include "timing/timing.hpp"
#include "udp/udp.hpp"

int main(int argc, char** argv) {
  // Options Declaration
  Options opts("ik_stream");
  HaptXConfig haptx_config;
  IKConfig ik_config;
  ProfileConfig profile_config;
  StreamConfig stream_config;
  haptx_config.register_options(opts);
  ik_config.register_options(opts);
  profile_config.register_options(opts);
  stream_config.register_options(opts);
  opts.parse(argc, argv);
  if (haptx_config.process_options() || ik_config.process_options() ||
      profile_config.process_options() || stream_config.process_options()) {
    return 1;
  }

  stopOnCtrlC();
  printf("\nHAPTX IK STREAM\n");
  printf("===============\n");
  fflush(stdout);

  // HaptX: Airpack -> gloves -> profile. From here on, exit only with exitNow().
  HaptxSystem haptx_system;
  const std::shared_ptr<Airpack> airpack = findAirpack(haptx_system);
  if (airpack == nullptr) {
    exitNow(1);
  }
  std::vector<GloveDevice> gloves;
  if (!findGloves(*airpack, haptx_config.sides, &gloves) || !initGloves(&gloves)) {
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
  printf("Streaming %zu glove(s) to %s:%d at %.0f Hz, IK %s. Ctrl-C to stop.\n\n", hands.size(),
         stream_config.host.c_str(), stream_config.port, stream_config.rate_hz,
         ik_config.name().c_str());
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
    if (stream_config.table && table_every.due()) {
      table.draw(hands, nullptr);
    }
    rate.sleep();
  }

  printf("\nStopping.\n");
  exitNow(0);
}
