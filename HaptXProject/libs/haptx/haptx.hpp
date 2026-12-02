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

// Whose hand the IK solves for (loadUserProfile()):
//   dashboard  the user profile made in the Dashboard (its active user)
//   hand       made here from two measurements of your hand -- no Dashboard
//   size       the average hand for a glove size
struct ProfileConfig {
  std::string source = "dashboard";
  float hand_length_mm = 0.0f;   // tip of the middle finger to the wrist crease
  float hand_breadth_mm = 0.0f;  // across the index and pinky knuckles
  std::string size = "medium";

  void register_options(Options& o) {
    o.add("profile.source", source, "Hand profile ['dashboard', 'hand', 'size']");
    o.add("profile.hand_length_mm", hand_length_mm,
          "source hand: middle fingertip to wrist crease [mm]");
    o.add("profile.hand_breadth_mm", hand_breadth_mm,
          "source hand: across the index and pinky knuckles [mm]");
    o.add("profile.size", size, "source size: ['small', 'medium', 'large', 'extra_large']");
  }

  int process_options() {
    if (source == "hand") {
      // Wide limits, mainly to catch centimetres
      if (hand_length_mm < 100.0f || hand_length_mm > 300.0f || hand_breadth_mm < 50.0f ||
          hand_breadth_mm > 150.0f) {
        printf("profile.source hand: set profile.hand_length_mm (100-300) and "
               "profile.hand_breadth_mm (50-150) in mm, got %.1f and %.1f.\n",
               hand_length_mm, hand_breadth_mm);
        return 1;
      }
    } else if (source == "size") {
      if (size != "small" && size != "medium" && size != "large" && size != "extra_large") {
        printf("profile.size must be small, medium, large or extra_large, got '%s'.\n",
               size.c_str());
        return 1;
      }
    } else if (source != "dashboard") {
      printf("profile.source must be dashboard, hand or size, got '%s'.\n", source.c_str());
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

// The hand geometry the IK fits the glove data to (ProfileConfig). Run after the
// HaptxSystem is created.
inline bool loadUserProfile(const ProfileConfig& config, UserProfile* profile) {
  if (config.source == "hand") {
    // The same two measurements the Dashboard asks for; the SDK extrapolates
    // every finger bone from them.
    if (!UserProfile::createFromBasicHandDims(config.hand_length_mm / 1000.0f,
                                              config.hand_breadth_mm / 1000.0f, profile)) {
      printf("Could not make a hand profile from %.0f x %.0f mm (profile.hand_length_mm x "
             "profile.hand_breadth_mm).\n",
             config.hand_length_mm, config.hand_breadth_mm);
      return false;
    }
    profile->name = L"settings";
    printf("Hand profile from the settings: %.0f mm long, %.0f mm wide.\n", config.hand_length_mm,
           config.hand_breadth_mm);
    return true;
  }
  if (config.source == "size") {
    *profile = UserProfile(config.size);
    printf("Hand profile: the average hand for a %s glove.\n", config.size.c_str());
    return true;
  }

  // dashboard: the active user. Without one the IK falls back to an average
  // hand, and the angles will be off for yours.
  *profile = UserProfile();
  if (auto username = UserProfileDatabase::getActiveUsername(); username && !username->empty()) {
    if (auto stored = UserProfileDatabase::getUserProfile(*username); stored) {
      *profile = *stored;
      printf("Hand profile: the Dashboard's active user, %ls.\n", username->c_str());
    } else {
      printf("No stored profile for the Dashboard's active user %ls -- using an average hand.\n",
             username->c_str());
    }
  } else {
    printf("No active user in the Dashboard -- using an average hand. Create a user there, or\n"
           "set profile.source: hand with your hand's measurements.\n");
  }
  return true;
}
