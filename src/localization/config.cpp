#include "localization/config.h"

#include <cmath>
#include <fstream>
#include <functional>
#include <map>
#include <stdexcept>

namespace loc {
namespace {

double toDouble(const std::string& text) {
  std::size_t used = 0;
  const double value = std::stod(text, &used);
  if (used != text.size() || !std::isfinite(value)) throw std::invalid_argument(text);
  return value;
}

int toInt(const std::string& text) {
  std::size_t used = 0;
  const int value = std::stoi(text, &used);
  if (used != text.size()) throw std::invalid_argument(text);
  return value;
}

bool toBool(const std::string& text) {
  if (text == "true") return true;
  if (text == "false") return false;
  throw std::invalid_argument(text);
}

Method toMethod(const std::string& text) {
  Method method;
  if (!parseMethod(text, &method)) throw std::invalid_argument(text);
  return method;
}

std::string trim(const std::string& text) {
  const auto first = text.find_first_not_of(" \t\r");
  if (first == std::string::npos) return "";
  return text.substr(first, text.find_last_not_of(" \t\r") - first + 1);
}

using Setter = std::function<void(const std::string&, AppConfig*)>;

#define LOC_SETTING(key, field, parse)                                   \
  {                                                                      \
    key, [](const std::string& v, AppConfig* c) { c->field = parse(v); } \
  }

const std::map<std::string, Setter>& setters() {
  static const std::map<std::string, Setter> table = {
      LOC_SETTING("method", localizer.registration.method, toMethod),
      LOC_SETTING("scan.min_points", scan_min_points, toInt),
      {"map.path", [](const std::string& v, AppConfig* c) { c->map_path = v; }},
      LOC_SETTING("map.voxel_size", localizer.map_voxel_size, toDouble),
      LOC_SETTING("map.local_radius", localizer.registration.local_map_radius, toDouble),
      LOC_SETTING("map.local_refresh", localizer.registration.local_map_refresh, toDouble),
      LOC_SETTING("sensor.yaw_deg", sensor.yaw_deg, toDouble),
      LOC_SETTING("sensor.flip_y", sensor.flip_y, toBool),
      LOC_SETTING("sensor.flip_z", sensor.flip_z, toBool),
      LOC_SETTING("filter.voxel_size", localizer.preprocess.voxel_size, toDouble),
      LOC_SETTING("filter.min_range", localizer.preprocess.min_range, toDouble),
      LOC_SETTING("filter.max_range", localizer.preprocess.max_range, toDouble),
      LOC_SETTING("filter.remove_ground", localizer.preprocess.remove_ground, toBool),
      LOC_SETTING("filter.ground_z_max", localizer.preprocess.ground_z_max, toDouble),
      LOC_SETTING("filter.outlier_removal", localizer.preprocess.outlier_removal, toBool),
      LOC_SETTING("filter.outlier_neighbors", localizer.preprocess.outlier_neighbors, toInt),
      LOC_SETTING("filter.outlier_stddev", localizer.preprocess.outlier_stddev, toDouble),
      LOC_SETTING("icp.max_iterations", localizer.registration.icp.max_iterations, toInt),
      LOC_SETTING("icp.max_correspondence_distance",
                  localizer.registration.icp.max_correspondence_distance, toDouble),
      LOC_SETTING("icp.transformation_epsilon", localizer.registration.icp.transformation_epsilon,
                  toDouble),
      LOC_SETTING("icp.fitness_epsilon", localizer.registration.icp.fitness_epsilon, toDouble),
      LOC_SETTING("ndt.resolution", localizer.registration.ndt.resolution, toDouble),
      LOC_SETTING("ndt.step_size", localizer.registration.ndt.step_size, toDouble),
      LOC_SETTING("ndt.transformation_epsilon", localizer.registration.ndt.transformation_epsilon,
                  toDouble),
      LOC_SETTING("ndt.max_iterations", localizer.registration.ndt.max_iterations, toInt),
      LOC_SETTING("gate.inlier_distance", localizer.registration.inlier_distance, toDouble),
      LOC_SETTING("gate.min_points", localizer.gates.min_points, toInt),
      LOC_SETTING("gate.min_spread", localizer.gates.min_spread, toDouble),
      LOC_SETTING("gate.min_inlier_ratio", localizer.gates.min_inlier_ratio, toDouble),
      LOC_SETTING("gate.max_inlier_rmse", localizer.gates.max_inlier_rmse, toDouble),
      LOC_SETTING("gate.max_translation_correction", localizer.gates.max_translation_correction,
                  toDouble),
      LOC_SETTING("gate.max_rotation_correction", localizer.gates.max_rotation_correction,
                  toDouble),
      LOC_SETTING("motion.enabled", localizer.motion_prediction, toBool),
      LOC_SETTING("motion.max_extrapolation", localizer.max_extrapolation, toDouble),
      LOC_SETTING("recovery.after", localizer.recovery_after, toInt),
  };
  return table;
}

#undef LOC_SETTING

}  // namespace

void applySetting(const std::string& key, const std::string& value, AppConfig* config) {
  const auto setter = setters().find(key);
  if (setter == setters().end()) throw std::invalid_argument("unknown setting: " + key);
  try {
    setter->second(value, config);
  } catch (const std::logic_error&) {
    throw std::invalid_argument("bad value for " + key + ": '" + value + "'");
  }
}

void loadConfig(const std::string& path, AppConfig* config) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open config file: " + path);
  std::string line;
  for (int number = 1; std::getline(file, line); ++number) {
    line = trim(line.substr(0, line.find('#')));
    if (line.empty()) continue;
    const auto equals = line.find('=');
    if (equals == std::string::npos)
      throw std::invalid_argument(path + ":" + std::to_string(number) + ": expected key = value");
    applySetting(trim(line.substr(0, equals)), trim(line.substr(equals + 1)), config);
  }
}

}  // namespace loc
