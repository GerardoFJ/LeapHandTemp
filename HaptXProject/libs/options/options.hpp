#pragma once
#include <CLI/CLI.hpp>
#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <cstdlib>
#include <functional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// Main class for parsing options. Every option has one dotted key, e.g. "stream.rate":
//   command line   --stream.rate 60
//   YAML (-c)      stream:
//                    rate: 60
// The command line wins over the YAML file, which wins over the default in the code.
class Options {
public:
  // Initialize options CLI
  explicit Options(const std::string& name) : app_(name) {
    app_.add_option("-c,--config", config_path_, "YAML config file");
  }

  // One call = YAML key "teleop.rate" + CLI flag "--teleop.rate"
  template <typename T>
  void add(const std::string& key, T& field, const std::string& help = "") {
    auto* opt = app_.add_option("--" + key, field, help)->capture_default_str();
    keys_.insert(key);
    loaders_.push_back([key, &field, opt](const YAML::Node& root) {
      if (opt->count() > 0) return; // CLI overrides
      auto n = lookup(root,key);
      if (n.IsNull()) return;
      try {
        field = n.template as<T>(); // Save value as data type
      } catch (const YAML::Exception&) {
        throw std::runtime_error("bad value for '" + key + "'");
      }
    });
  }

  // A command-line switch, e.g. --list: true when given. Not read from YAML.
  void flag(const std::string& key, bool& field, const std::string& help = "") {
    app_.add_flag("--" + key, field, help);
  }

  void parse(int argc, char** argv) {
    try { app_.parse(argc, argv); }
    catch (const CLI::ParseError& e) { std::exit(app_.exit(e)); }

    if (config_path_.empty()) return;
    try {
      YAML::Node root = YAML::LoadFile(config_path_);
      for (auto& load : loaders_) load(root);
      warnUnknown(root, "");
    } catch (const std::exception& e) {
      printf("Config %s: %s\n", config_path_.c_str(), e.what());
      std::exit(1);
    }
  }

private:
  static YAML::Node lookup(const YAML::Node& root, const std::string& key) {
    YAML::Node cur = YAML::Clone(root);
    std::stringstream ss(key);
    std::string part;
    while (std::getline(ss, part, '.')) {
      if (!cur.IsMap() || !cur[part]) return YAML::Node();
      cur.reset(cur[part]);   // reset, NOT '=' (yaml-cpp gotcha)
    }
    return cur;
  }

  // A misspelled key would silently keep its default; say so instead.
  void warnUnknown(const YAML::Node& node, const std::string& prefix) const {
    if (!node.IsMap()) {
      if (!prefix.empty() && keys_.count(prefix) == 0) {
        printf("Config %s: unknown key '%s' (ignored)\n", config_path_.c_str(), prefix.c_str());
      }
      return;
    }
    for (const auto& item : node) {
      const std::string name = item.first.as<std::string>();
      warnUnknown(item.second, prefix.empty() ? name : prefix + "." + name);
    }
  }

  CLI::App app_;
  std::string config_path_;
  std::set<std::string> keys_;
  std::vector<std::function<void(const YAML::Node&)>> loaders_;
};
