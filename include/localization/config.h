// "key = value" configuration files.
#pragma once

#include <string>

#include "localization/localizer.h"

namespace loc {

// The defaults here must match config/default.cfg, so that running ./cloud_loc
// without --config behaves the same as running with it.
struct AppConfig {
  AppConfig() {
    localizer.registration.method = Method::kNdt;
    localizer.preprocess.min_range = 2.83;  // drops returns from the ego vehicle
  }

  LocalizerConfig localizer;
  int scan_min_points = 5000;  // raw points accumulated per scan
  std::string map_path = "maps/map.pcd";
  // CARLA 0.9.9 reports LiDAR points a quarter turn from the vehicle axes with z
  // pointing down.
  SensorFrame sensor{90.0, false, true};
};

// Applies one setting. Throws std::invalid_argument for unknown keys or bad values.
void applySetting(const std::string& key, const std::string& value, AppConfig* config);

// Applies every setting in the file; '#' starts a comment.
void loadConfig(const std::string& path, AppConfig* config);

}  // namespace loc
