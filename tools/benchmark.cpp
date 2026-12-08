// Offline benchmark: drives a scripted trajectory through the map with the
// synthetic LiDAR in replay_lidar.h and measures the localizer. Also runs a
// perturbed-initial-guess study on one recorded CARLA scan.
//
// These are replay measurements, not CARLA simulator results.

#include <pcl/io/pcd_io.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "localization/config.h"
#include "localization/evaluation.h"
#include "localization/transforms.h"
#include "replay_lidar.h"

namespace {

using loc::AppConfig;
using loc::Cloud;

constexpr double kDriveLength = 180.0;  // metres, beyond the 170 m requirement

struct Drive {
  double speed = 8.0;     // m/s
  double period = 0.1;    // seconds between scans
  bool realtime = false;  // next scan is no sooner than the last update finished
};

// A gently weaving path along the road: lateral amplitude 1.5 m, with the car
// accelerating from rest at 3 m/s^2 so the first updates have no velocity.
Eigen::Matrix4d truePose(double travelled) {
  const double amplitude = 1.5;
  const double wavenumber = 2.0 * M_PI / 60.0;
  loc::Pose6 pose;
  pose.x = travelled;
  pose.y = amplitude * (1.0 - std::cos(wavenumber * travelled)) / 2.0;
  pose.yaw = std::atan(amplitude * wavenumber * std::sin(wavenumber * travelled) / 2.0);
  return loc::toMatrix(pose);
}

double travelledAt(double time, double speed) {
  const double acceleration = 3.0;
  const double ramp = speed / acceleration;
  if (time < ramp) return 0.5 * acceleration * time * time;
  return 0.5 * speed * ramp + speed * (time - ramp);
}

double percentile(std::vector<double> values, double fraction) {
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const std::size_t rank = static_cast<std::size_t>(std::ceil(fraction * values.size()));
  return values[std::min(values.size() - 1, rank > 0 ? rank - 1 : 0)];
}

double mean(const std::vector<double>& values) {
  double sum = 0.0;
  for (const double value : values) sum += value;
  return values.empty() ? 0.0 : sum / values.size();
}

struct Summary {
  int scans = 0;
  int accepted = 0;
  int recovered = 0;
  double mean_error = 0.0;
  double max_error = 0.0;
  double mean_latency = 0.0;
  double p95_latency = 0.0;
  double mean_points = 0.0;
  double verified_distance = 0.0;
  bool within_limits = false;
};

Summary runDrive(const AppConfig& config, const Cloud::ConstPtr& map, const Cloud::ConstPtr& world,
                 const Drive& drive, unsigned seed, std::ofstream* trace) {
  loc::Localizer localizer(config.localizer, map);
  loc::replay::ReplayLidar lidar(world, loc::replay::LidarModel(), seed);
  loc::RubricTracker tracker;
  localizer.initialize(truePose(0.0), 0.0);  // the only use of truth by the localizer

  Summary summary;
  std::vector<double> latencies;
  std::vector<double> points;
  double time = drive.period;
  while (travelledAt(time, drive.speed) <= kDriveLength) {
    const Eigen::Matrix4d truth = truePose(travelledAt(time, drive.speed));
    const Cloud::Ptr scan = lidar.scan(truth);
    const loc::Estimate estimate = localizer.update(*scan, time);
    tracker.add(truth(0, 3), truth(1, 3), estimate.pose(0, 3), estimate.pose(1, 3));

    ++summary.scans;
    if (estimate.status != loc::Status::kPredicted) ++summary.accepted;
    if (estimate.status == loc::Status::kRecovered) ++summary.recovered;
    latencies.push_back(estimate.latency_ms);
    points.push_back(static_cast<double>(estimate.filtered->size()));
    if (trace) {
      *trace << time << ',' << tracker.distance() << ',' << tracker.error() << ','
             << estimate.latency_ms << ',' << loc::toString(estimate.status) << '\n';
    }
    // Once hopelessly lost there is nothing more to measure.
    if (tracker.error() > 20.0) break;
    time += drive.realtime ? std::max(drive.period, estimate.latency_ms / 1000.0) : drive.period;
  }
  summary.mean_error = tracker.meanError();
  summary.max_error = tracker.maxError();
  summary.mean_latency = mean(latencies);
  summary.p95_latency = percentile(latencies, 0.95);
  summary.mean_points = mean(points);
  summary.verified_distance = tracker.verifiedDistance();
  summary.within_limits = tracker.passed();
  return summary;
}

const char* kDriveHeader =
    "experiment,method,setting,speed_mps,period_s,scans,accept_rate,recovered,mean_error_m,"
    "max_error_m,mean_latency_ms,p95_latency_ms,mean_points,distance_within_limit_m,"
    "within_rubric_limits";

void report(std::ofstream* csv, const std::string& experiment, const AppConfig& config,
            const std::string& setting, const Drive& drive, const Summary& s) {
  char line[512];
  std::snprintf(
      line, sizeof(line), "%s,%s,%s,%.1f,%.2f,%d,%.4f,%d,%.4f,%.4f,%.2f,%.2f,%.0f,%.1f,%s",
      experiment.c_str(), loc::toString(config.localizer.registration.method), setting.c_str(),
      drive.speed, drive.period, s.scans, static_cast<double>(s.accepted) / s.scans, s.recovered,
      s.mean_error, s.max_error, s.mean_latency, s.p95_latency, s.mean_points, s.verified_distance,
      s.within_limits ? "yes" : "no");
  *csv << line << std::endl;  // keep partial results if interrupted
  std::cout << line << std::endl;
}

// Registers one recorded scan from initial guesses offset from the reference.
void initialErrorStudy(const AppConfig& base, const Cloud::ConstPtr& map,
                       const Cloud::ConstPtr& scan, const std::string& output) {
  std::ofstream csv(output);
  csv << "method,offset_m,yaw_offset_deg,trials,successes,mean_final_error_m,mean_latency_ms\n";
  // Reference pose published with the scan in the course alignment exercise.
  const double reference_x = 2.62296;
  const double reference_y = 0.0384164;
  const double offsets[] = {0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0};
  const double yaws[] = {0.0, 10.0, 20.0};

  for (const auto method : {loc::Method::kIcp, loc::Method::kNdt, loc::Method::kHybrid}) {
    AppConfig config = base;
    config.localizer.registration.method = method;
    loc::ScanMatcher matcher(config.localizer.registration, map);
    const Cloud::Ptr filtered = loc::preprocessScan(*scan, config.localizer.preprocess);
    for (const double offset : offsets) {
      for (const double yaw : yaws) {
        int successes = 0;
        const int trials = 8;
        std::vector<double> errors;
        std::vector<double> latencies;
        for (int i = 0; i < trials; ++i) {
          const double heading = 2.0 * M_PI * i / trials;
          loc::Pose6 guess;
          guess.x = reference_x + offset * std::cos(heading);
          guess.y = reference_y + offset * std::sin(heading);
          guess.yaw = (i % 2 ? -yaw : yaw) * M_PI / 180.0;
          const auto start = std::chrono::steady_clock::now();
          const loc::RegistrationResult result = matcher.align(filtered, loc::toMatrix(guess));
          latencies.push_back(
              std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
                  .count());
          const double error = std::hypot(result.transform(0, 3) - reference_x,
                                          result.transform(1, 3) - reference_y);
          errors.push_back(error);
          if (error < 0.3) ++successes;
        }
        csv << loc::toString(method) << ',' << offset << ',' << yaw << ',' << trials << ','
            << successes << ',' << mean(errors) << ',' << mean(latencies) << '\n';
      }
    }
  }
}

// Reports what one recorded CARLA scan registers to, per method.
void recordedScanCheck(const AppConfig& base, const Cloud::ConstPtr& map,
                       const Cloud::ConstPtr& scan, const std::string& output) {
  std::ofstream csv(output);
  csv << "method,x_m,y_m,yaw_rad,error_to_reference_m,inlier_ratio,inlier_rmse_m\n";
  for (const auto method : {loc::Method::kIcp, loc::Method::kNdt, loc::Method::kHybrid}) {
    AppConfig config = base;
    config.localizer.registration.method = method;
    loc::ScanMatcher matcher(config.localizer.registration, map);
    loc::Pose6 guess;
    guess.x = 2.0;
    const loc::RegistrationResult r = matcher.align(
        loc::preprocessScan(*scan, config.localizer.preprocess), loc::toMatrix(guess));
    const loc::Pose6 pose = loc::toPose(r.transform);
    csv << loc::toString(method) << ',' << pose.x << ',' << pose.y << ',' << pose.yaw << ','
        << std::hypot(pose.x - 2.62296, pose.y - 0.0384164) << ',' << r.inlier_ratio << ','
        << r.inlier_rmse << '\n';
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) {
    std::cerr << "usage: loc_benchmark <map.pcd> <recorded_scan.pcd> <output_dir> [config.cfg]\n";
    return 2;
  }
  Cloud::Ptr full(new Cloud);
  Cloud::Ptr recorded(new Cloud);
  if (pcl::io::loadPCDFile(argv[1], *full) != 0 || pcl::io::loadPCDFile(argv[2], *recorded) != 0) {
    std::cerr << "failed to load input clouds\n";
    return 1;
  }
  const std::string out = argv[3];
  AppConfig base;
  if (argc > 4) loc::loadConfig(argv[4], &base);

  // Disjoint halves: the matcher's map and the points the sensor "sees".
  Cloud::Ptr map(new Cloud);
  Cloud::Ptr world(new Cloud);
  loc::replay::splitCloud(*full, 7, map.get(), world.get());

  recordedScanCheck(base, full, recorded, out + "/recorded_scan.csv");
  initialErrorStudy(base, full, recorded, out + "/initial_error.csv");

  std::ofstream csv(out + "/drives.csv");
  csv << kDriveHeader << '\n';
  const loc::Method methods[] = {loc::Method::kIcp, loc::Method::kNdt, loc::Method::kHybrid};

  // 1. Method comparison at three speeds, with per-scan traces at 8 m/s.
  for (const auto method : methods) {
    for (const double speed : {4.0, 8.0, 16.0}) {
      AppConfig config = base;
      config.localizer.registration.method = method;
      Drive drive;
      drive.speed = speed;
      std::ofstream trace;
      if (speed == 8.0) {
        trace.open(out + "/trace_" + loc::toString(method) + ".csv");
        trace << "time_s,distance_m,error_m,latency_ms,status\n";
      }
      report(&csv, "methods", config, "default", drive,
             runDrive(config, map, world, drive, 1, trace.is_open() ? &trace : nullptr));
    }
  }
  // 2. Slow processing: longer gaps between scans, and latency-coupled timing.
  for (const auto method : methods) {
    AppConfig config = base;
    config.localizer.registration.method = method;
    for (const double period : {0.25, 0.5}) {
      Drive drive;
      drive.period = period;
      report(&csv, "scan_gap", config, "default", drive,
             runDrive(config, map, world, drive, 1, nullptr));
    }
    Drive drive;
    drive.period = 1.0 / 60.0;
    drive.realtime = true;
    report(&csv, "realtime", config, "default", drive,
           runDrive(config, map, world, drive, 1, nullptr));
  }
  // 3. Voxel size.
  for (const auto method : methods) {
    for (const double voxel : {0.25, 0.5, 1.0, 1.5, 2.0}) {
      AppConfig config = base;
      config.localizer.registration.method = method;
      config.localizer.preprocess.voxel_size = voxel;
      Drive drive;
      report(&csv, "voxel", config, std::to_string(voxel).substr(0, 4), drive,
             runDrive(config, map, world, drive, 1, nullptr));
    }
  }
  // 4. Ablations on the default method.
  const std::vector<std::pair<std::string, std::vector<std::pair<std::string, std::string>>>>
      variants = {{"baseline", {}},
                  {"no_prediction", {{"motion.enabled", "false"}}},
                  {"local_map_45m", {{"map.local_radius", "45"}}},
                  {"map_voxel_0.5", {{"map.voxel_size", "0.5"}}},
                  {"ground_removed", {{"filter.remove_ground", "true"}}},
                  {"outlier_removal", {{"filter.outlier_removal", "true"}}},
                  {"max_range_20m", {{"filter.max_range", "20"}}}};
  for (const auto method : methods) {
    for (const auto& variant : variants) {
      for (const double period : {0.1, 0.25}) {
        AppConfig config = base;
        config.localizer.registration.method = method;
        for (const auto& setting : variant.second)
          loc::applySetting(setting.first, setting.second, &config);
        Drive drive;
        drive.period = period;
        report(&csv, "ablation", config, variant.first, drive,
               runDrive(config, map, world, drive, 1, nullptr));
      }
    }
  }
  // 5. Repeatability across noise seeds.
  for (const auto method : methods) {
    for (unsigned seed = 1; seed <= 5; ++seed) {
      AppConfig config = base;
      config.localizer.registration.method = method;
      Drive drive;
      report(&csv, "seeds", config, "seed" + std::to_string(seed), drive,
             runDrive(config, map, world, drive, seed, nullptr));
    }
  }
  return 0;
}
