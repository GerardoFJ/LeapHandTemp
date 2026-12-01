#pragma once
#include "platform/platform.hpp"
#include "options/options.hpp"

#include <HaptxApi/airpack.h>
#include <HaptxApi/enum.h>
#include <HaptxApi/enum_to_string.h>
#include <HaptxApi/glove.h>
#include <HaptxApi/haptx_system.h>
#include <HaptxApi/logging.h>
#include <HaptxApi/mocap_system.h>
#include <HaptxApi/peripheral.h>
#include <HaptxApi/user_profile.h>
#include <HaptxApi/user_profile_database.h>

#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

using namespace HaptxApi;

// Which gloves to use.
struct HaptXConfig {
  std::string hand = "both";
  std::vector<RelativeDirection> sides;  // from `hand` by process_options(), left first

  void register_options(Options& o) {
    o.add("haptx.hand", hand, "Hand selection ['right', 'left', 'both']");
  }

  int process_options() {
    sides.clear();
    if (hand == "left" || hand == "both") {
      sides.push_back(RD_LEFT);
    }
    if (hand == "right" || hand == "both") {
      sides.push_back(RD_RIGHT);
    }
    if (sides.empty()) {
      printf("Hand selection '%s' is not valid (left, right or both).\n", hand.c_str());
      return 1;
    }
    return 0;
  }
};

// One glove: found on the Airpack by findGloves(), started by initGloves().
struct GloveDevice {
  RelativeDirection side = RD_LEFT;
  char letter = 'L';                        // the glove's letter in the UDP messages
  int slot = 0;                             // Airpack peripheral connector
  std::shared_ptr<Peripheral> peripheral;   // as attached, before init
  std::shared_ptr<MocapSystem> mocap;
  std::shared_ptr<Glove> glove;             // set by initGloves()
};

inline const char* sideName(RelativeDirection side) { return side == RD_LEFT ? "left" : "right"; }

// ---------------------------------------------------------------------------
// Process control
// ---------------------------------------------------------------------------

// Ends the process right away. The SDK's shutdown (MocapSystem::shutdown(),
// Airpack::shutdown()) and the HaptxSystem destructor never return under Wine
// -- they wait on a USB pipe -- so once the SDK has started, every exit goes
// through here, after releasing whatever the gloves must not keep doing.
[[noreturn]] inline void exitNow(int code) {
  fflush(stdout);
  fflush(stderr);
  TerminateProcess(GetCurrentProcess(), static_cast<UINT>(code));
  std::_Exit(code);
}

// Ctrl-C ends the main loop (while (keepRunning())) instead of the process, so
// the program can still release the gloves.
inline std::atomic<bool> g_running{true};
inline void onStopSignal(int) { g_running = false; }
inline void stopOnCtrlC() {
  std::signal(SIGINT, onStopSignal);
  std::signal(SIGTERM, onStopSignal);
}
inline bool keepRunning() { return g_running; }

// Prints the SDK's log. It shreds a live table, so only use it without one.
inline void printSdkLog() {
  (void)Logging::registerOutput("debug", std::make_shared<Logging::StdErrLogWriter>());
}

// ---------------------------------------------------------------------------
// Devices
// ---------------------------------------------------------------------------

// The first Airpack, or nullptr.
inline std::shared_ptr<Airpack> findAirpack(HaptxSystem& system) {
  system.detectDevices(PluginType::NATIVE_SDK);
  const auto& airpacks = system.getAirpacks();
  if (airpacks.empty()) {
    printf("No Airpack found. Is it powered, connected over USB, and are the USB\n");
    printf("devices bound to WinUSB/USBCCGP in this Wine prefix?\n");
    return nullptr;
  }
  return airpacks.front();
}

// Finds the glove of each side by its handedness, not its slot, so a side
// always gets its own glove whichever connector it is on.
inline bool findGloves(const Airpack& airpack, const std::vector<RelativeDirection>& sides,
                       std::vector<GloveDevice>* gloves) {
  auto peripherals = airpack.getAttachedPeripherals();
  auto mocap_systems = airpack.getMocapSystems();
  if (!peripherals || !mocap_systems) {
    printf("The Airpack did not report its peripherals or mocap systems.\n");
    return false;
  }

  gloves->clear();
  for (const RelativeDirection side : sides) {
    bool found = false;
    for (const auto& [slot, peripheral] : *peripherals) {
      const auto* glove = dynamic_cast<const Glove*>(peripheral.get());
      if (glove == nullptr || glove->handedness != side) {
        continue;
      }
      const auto mocap = mocap_systems->find(slot);
      if (mocap == mocap_systems->end() || mocap->second == nullptr) {
        continue;
      }
      GloveDevice device;
      device.side = side;
      device.letter = side == RD_LEFT ? 'L' : 'R';
      device.slot = slot;
      device.peripheral = peripheral;
      device.mocap = mocap->second;
      gloves->push_back(device);
      printf("%s glove: slot %d, %s\n", side == RD_LEFT ? "Left" : "Right", slot,
             peripheral->casual_name.c_str());
      found = true;
      break;
    }
    if (!found) {
      printf("No %s glove with a mocap system.%s\n", sideName(side),
             sides.size() == 2 ? " Use --haptx.hand left or right for one glove." : "");
      return false;
    }
  }
  return true;
}

// Starts each glove's motion capture.
inline bool initGloves(std::vector<GloveDevice>* gloves) {
  for (GloveDevice& device : *gloves) {
    if (auto ret = device.mocap->init(); !ret) {
      printf("MocapSystem::init() returned %s for the %s glove.\n", toString(ret.error()).c_str(),
             sideName(device.side));
      return false;
    }
    device.glove = device.mocap->getGlove();
    if (device.glove == nullptr) {
      printf("MocapSystem::getGlove() returned nullptr for the %s glove.\n", sideName(device.side));
      return false;
    }
  }
  return true;
}

// The Dashboard's active user profile: the hand geometry the IK uses. Without
// one the IK falls back to a default hand, and the angles will be off for yours.
inline UserProfile loadUserProfile() {
  UserProfile profile;
  if (auto username = UserProfileDatabase::getActiveUsername(); username) {
    if (auto stored = UserProfileDatabase::getUserProfile(*username); stored) {
      profile = *stored;
      printf("Using the active user profile.\n");
    } else {
      printf("No stored profile for the active user -- using a default hand.\n");
    }
  } else {
    printf("No active user profile -- using a default hand. Create one in the Dashboard.\n");
  }
  return profile;
}
