// LiDAR scan-to-map localization of a manually driven CARLA vehicle.
//
// Derived from c3-main.cpp of Udacity's nd0013_cd2693 starter code (CARLA setup,
// keyboard control and viewer layout); localization, scan hand-off, validation,
// logging and evaluation were added on top. See NOTICE.md.
//
// Ground truth is read for two purposes only: to define the map origin at start
// up (the vehicle spawns at the map origin) and to evaluate the estimate. The
// Localizer has no access to it.

#include <carla/client/ActorBlueprint.h>
#include <carla/client/BlueprintLibrary.h>
#include <carla/client/Client.h>
#include <carla/client/Map.h>
#include <carla/client/Sensor.h>
#include <carla/client/Vehicle.h>
#include <carla/geom/Location.h>
#include <carla/geom/Transform.h>
#include <carla/sensor/data/LidarMeasurement.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "helper.h"
#include "localization/config.h"
#include "localization/evaluation.h"
#include "localization/localizer.h"
#include "localization/scan_buffer.h"
#include "localization/transforms.h"

namespace cc = carla::client;
namespace cg = carla::geom;
namespace csd = carla::sensor::data;

using namespace std::chrono_literals;

namespace {

// Returns closer than this (squared, m^2) hit the ego vehicle.
constexpr double kMinRangeSquared = 8.0;

// The map origin is this spawn point, so it is not a runtime option.
constexpr std::size_t kSpawnPoint = 1;
constexpr std::size_t kVehicleBlueprint = 12;  // as in the starter code

// Set by Ctrl+C or kill, so that the spawned actors are still removed.
volatile std::sig_atomic_t stop_requested = 0;
void requestStop(int) { stop_requested = 1; }

// Filled by the keyboard callback, which runs inside viewer->spinOnce().
std::vector<ControlState> pending_controls;
bool refresh_view = false;

struct Options {
  loc::AppConfig config;
  std::string host = "localhost";
  std::uint16_t port = 2000;  // CARLA RPC port
  std::string log_path = "localization_log.csv";
  std::string screenshot_path;  // saved when the run passes or fails
  std::string label;            // extra on-screen text
  bool exit_on_result = false;
  bool diagnose = false;  // test sensor orientations on the first scan, then exit
};

Options parseOptions(int argc, char** argv) {
  Options options;
  // Settings are applied in command-line order, so --set can override --config.
  for (int i = 1; i < argc; ++i) {
    const std::string flag = argv[i];
    if (flag == "--exit-on-result") {
      options.exit_on_result = true;
      continue;
    }
    if (flag == "--diagnose") {
      options.diagnose = true;
      continue;
    }
    if (i + 1 >= argc) throw std::invalid_argument("missing value for " + flag);
    const std::string value = argv[++i];
    if (flag == "--config") {
      loc::loadConfig(value, &options.config);
    } else if (flag == "--set") {
      const auto equals = value.find('=');
      if (equals == std::string::npos) throw std::invalid_argument("--set needs key=value");
      loc::applySetting(value.substr(0, equals), value.substr(equals + 1), &options.config);
    } else if (flag == "--host") {
      options.host = value;
    } else if (flag == "--port") {
      const int port = std::stoi(value);
      if (port <= 0 || port > 65535) throw std::invalid_argument("--port must be 1-65535");
      options.port = static_cast<std::uint16_t>(port);
    } else if (flag == "--log") {
      options.log_path = value;
    } else if (flag == "--screenshot") {
      options.screenshot_path = value;
    } else if (flag == "--label") {
      options.label = value;
    } else {
      throw std::invalid_argument("unknown option " + flag);
    }
  }
  return options;
}

// Registers one stationary scan, taken at the start pose, under every right-angle
// yaw and axis flip. The correct sensor orientation has by far the most inliers.
void diagnoseSensorFrame(const PointCloudT& raw, const loc::AppConfig& config,
                         const PointCloudT::Ptr& map) {
  loc::ScanMatcher matcher(config.localizer.registration, map);
  std::cout << "yaw_deg flip_y flip_z inlier_ratio rmse x y yaw" << std::endl;
  for (const double yaw : {0.0, 90.0, 180.0, 270.0}) {
    for (const bool flip_y : {false, true}) {
      for (const bool flip_z : {false, true}) {
        const loc::SensorFrame frame{yaw, flip_y, flip_z};
        const loc::RegistrationResult result = matcher.align(
            loc::preprocessScan(loc::toVehicleAxes(raw, frame), config.localizer.preprocess),
            Eigen::Matrix4d::Identity());
        const loc::Pose6 pose = loc::toPose(result.transform);
        std::cout << yaw << ' ' << flip_y << ' ' << flip_z << ' ' << result.inlier_ratio << ' '
                  << result.inlier_rmse << ' ' << pose.x << ' ' << pose.y << ' ' << pose.yaw
                  << std::endl;
      }
    }
  }
}

void keyboardEventOccurred(const pcl::visualization::KeyboardEvent& event, void*) {
  if (!event.keyDown()) return;
  const std::string key = event.getKeySym();
  if (key == "Right") {
    pending_controls.push_back(ControlState(0, -0.02, 0));
  } else if (key == "Left") {
    pending_controls.push_back(ControlState(0, 0.02, 0));
  } else if (key == "Up") {
    pending_controls.push_back(ControlState(0.1, 0, 0));
  } else if (key == "Down") {
    pending_controls.push_back(ControlState(-0.1, 0, 0));
  } else if (key == "a") {
    refresh_view = true;
  }
}

void actuate(ControlState response, cc::Vehicle::Control& state) {
  if (response.t > 0) {
    if (!state.reverse) {
      state.throttle = std::min(state.throttle + response.t, 1.0f);
    } else {
      state.reverse = false;
      state.throttle = std::min(response.t, 1.0f);
    }
  } else if (response.t < 0) {
    response.t = -response.t;
    if (state.reverse) {
      state.throttle = std::min(state.throttle + response.t, 1.0f);
    } else {
      state.reverse = true;
      state.throttle = std::min(response.t, 1.0f);
    }
  }
  state.steer = std::min(std::max(state.steer + response.s, -1.0f), 1.0f);
  state.brake = response.b;
}

void applyPendingControls(cc::Vehicle& vehicle, cc::Vehicle::Control& control) {
  if (pending_controls.empty()) return;
  for (const ControlState& state : pending_controls) actuate(state, control);
  pending_controls.clear();
  vehicle.ApplyControl(control);
}

void drawCar(const Pose& pose, int num, Color color, double alpha,
             pcl::visualization::PCLVisualizer::Ptr& viewer) {
  BoxQ box;
  box.bboxTransform = Eigen::Vector3f(pose.position.x, pose.position.y, 0);
  box.bboxQuaternion = getQuaternion(pose.rotation.yaw);
  box.cube_length = 4;
  box.cube_width = 2;
  box.cube_height = 2;
  renderBox(viewer, box, num, color, alpha);
}

Pose vehiclePose(cc::Vehicle& vehicle) {
  const auto transform = vehicle.GetTransform();
  return Pose(Point(transform.location.x, transform.location.y, transform.location.z),
              Rotate(transform.rotation.yaw * pi / 180, transform.rotation.pitch * pi / 180,
                     transform.rotation.roll * pi / 180));
}

void showText(pcl::visualization::PCLVisualizer::Ptr& viewer, const std::string& text, int y,
              const std::string& id, double r = 1.0, double g = 1.0, double b = 1.0) {
  viewer->removeShape(id);
  viewer->addText(text, 200, y, 32, r, g, b, id);
}

// Removes the spawned actors on every exit path, so that a restarted client does
// not collide with a leftover vehicle. It takes charge of the vehicle at once, in
// case setting up the sensor or the viewer fails.
class ActorGuard {
 public:
  explicit ActorGuard(boost::shared_ptr<cc::Vehicle> vehicle) : vehicle_(vehicle) {}
  ActorGuard(const ActorGuard&) = delete;
  ActorGuard& operator=(const ActorGuard&) = delete;
  void attach(boost::shared_ptr<cc::Sensor> sensor) { sensor_ = sensor; }
  ~ActorGuard() {
    if (sensor_) {
      attempt([this] { sensor_->Stop(); });
      attempt([this] { sensor_->Destroy(); });
    }
    attempt([this] { vehicle_->Destroy(); });
  }

 private:
  // One failed step must not skip the rest.
  template <typename Step>
  static void attempt(Step step) {
    try {
      step();
    } catch (const std::exception& error) {
      std::cerr << "cleanup failed: " << error.what() << std::endl;
    }
  }

  boost::shared_ptr<cc::Vehicle> vehicle_;
  boost::shared_ptr<cc::Sensor> sensor_;
};

int run(const Options& options) {
  // Load the map and build the localizer before touching the simulator.
  PointCloudT::Ptr map_cloud(new PointCloudT);
  if (pcl::io::loadPCDFile(options.config.map_path, *map_cloud) != 0) {
    std::cerr << "cannot load map " << options.config.map_path << std::endl;
    return 1;
  }
  std::cout << "Loaded " << map_cloud->size() << " map points" << std::endl;
  loc::Localizer localizer(options.config.localizer, map_cloud);

  std::ofstream log(options.log_path);
  if (!log) {
    std::cerr << "cannot write " << options.log_path << std::endl;
    return 1;
  }
  log << "time_s,distance_m,error_m,max_error_m,status,reason,latency_ms,raw_points,"
         "filtered_points,inlier_ratio,inlier_rmse_m,est_x,est_y,est_yaw,true_x,true_y,"
         "true_yaw,dropped_scans\n";

  auto client = cc::Client(options.host, options.port);
  client.SetTimeout(10s);  // a simulator that has just started answers slowly
  auto world = client.GetWorld();

  auto blueprint_library = world.GetBlueprintLibrary();
  auto vehicles = blueprint_library->Filter("vehicle");
  const auto spawn_points = world.GetMap()->GetRecommendedSpawnPoints();
  if (spawn_points.size() <= kSpawnPoint || vehicles->size() <= kVehicleBlueprint) {
    std::cerr << "the simulator does not offer the expected spawn point or vehicle" << std::endl;
    return 1;
  }
  // Declared before the guard: the sensor callback is stopped before this goes.
  loc::ScanBuffer scans(static_cast<std::size_t>(std::max(options.config.scan_min_points, 1)));
  std::signal(SIGINT, requestStop);
  std::signal(SIGTERM, requestStop);
  auto ego_actor = world.SpawnActor((*vehicles)[kVehicleBlueprint], spawn_points[kSpawnPoint]);
  auto vehicle = boost::static_pointer_cast<cc::Vehicle>(ego_actor);
  ActorGuard guard(vehicle);

  // LiDAR configuration (as supplied with the starter code).
  auto lidar_bp = *(blueprint_library->Find("sensor.lidar.ray_cast"));
  lidar_bp.SetAttribute("upper_fov", "15");
  lidar_bp.SetAttribute("lower_fov", "-25");
  lidar_bp.SetAttribute("channels", "32");
  lidar_bp.SetAttribute("range", "30");
  lidar_bp.SetAttribute("rotation_frequency", "60");
  lidar_bp.SetAttribute("points_per_second", "500000");
  // The mount offset is deliberately not applied to scans: map.pcd was built by
  // placing sensor-frame points at the vehicle pose, so registering a raw scan
  // yields the vehicle pose directly (see docs/architecture.md).
  const auto lidar_transform = cg::Transform(cg::Location(-0.5, 0, 1.8));
  auto lidar_actor = world.SpawnActor(lidar_bp, lidar_transform, ego_actor.get());
  auto lidar = boost::static_pointer_cast<cc::Sensor>(lidar_actor);
  guard.attach(lidar);

  pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("3D Viewer"));
  viewer->setBackgroundColor(0, 0, 0);
  viewer->setSize(1280, 720);
  viewer->registerKeyboardCallback(keyboardEventOccurred, nullptr);
  renderPointCloud(viewer, map_cloud, "map", Color(0, 0, 1));

  lidar->Listen([&scans](auto data) {
    auto measurement = boost::static_pointer_cast<csd::LidarMeasurement>(data);
    PointCloudT partial;
    for (auto detection : *measurement) {
      if (detection.x * detection.x + detection.y * detection.y + detection.z * detection.z >
          kMinRangeSquared) {
        partial.push_back(PointT(detection.x, detection.y, detection.z));
      }
    }
    scans.add(partial, measurement->GetTimestamp());
  });

  Pose reference;  // true start pose, which defines the map origin
  cc::Vehicle::Control control;
  loc::RubricTracker tracker;
  bool initialized = false;
  bool reported = false;
  Pose estimated;

  while (!viewer->wasStopped() && !stop_requested) {
    loc::Scan scan;
    if (!scans.take(&scan, 5ms)) {
      world.Tick(1s);
      viewer->spinOnce();
      if (initialized) applyPendingControls(*vehicle, control);
      continue;
    }
    if (options.diagnose) {
      diagnoseSensorFrame(*scan.cloud, options.config, map_cloud);
      break;
    }
    *scan.cloud = loc::toVehicleAxes(*scan.cloud, options.config.sensor);
    if (!initialized) {
      // Read only once sensor data is flowing: straight after spawning, the
      // client may not have received the actor's transform yet.
      reference = vehiclePose(*vehicle);
      localizer.initialize(Eigen::Matrix4d::Identity(), scan.timestamp);
      initialized = true;
      std::cout << "start position (" << reference.position.x << ", " << reference.position.y
                << "), yaw " << reference.rotation.yaw << " rad" << std::endl;
    }
    // Sample truth next to the scan, before the time spent registering it.
    Pose truth = vehiclePose(*vehicle) - reference;
    const loc::Estimate estimate = localizer.update(*scan.cloud, scan.timestamp);
    estimated = getPose(estimate.pose);
    tracker.add(truth.position.x, truth.position.y, estimated.position.x, estimated.position.y);

    const loc::RegistrationResult& match = estimate.registration;
    log << scan.timestamp << ',' << tracker.distance() << ',' << tracker.error() << ','
        << tracker.maxError() << ',' << loc::toString(estimate.status) << ',' << estimate.reason
        << ',' << estimate.latency_ms << ',' << scan.cloud->size() << ','
        << estimate.filtered->size() << ',' << match.inlier_ratio << ',' << match.inlier_rmse << ','
        << estimated.position.x << ',' << estimated.position.y << ',' << estimated.rotation.yaw
        << ',' << truth.position.x << ',' << truth.position.y << ',' << truth.rotation.yaw << ','
        << scans.dropped() << '\n';
    if (estimate.status == loc::Status::kPredicted) {
      std::cerr << "t=" << scan.timestamp << " update rejected (" << estimate.reason
                << "), showing predicted pose" << std::endl;
    }

    if (refresh_view) {
      viewer->setCameraPosition(estimated.position.x, estimated.position.y, 60,
                                estimated.position.x + 1, estimated.position.y + 1, 0, 0, 0, 1);
      refresh_view = false;
    }

    // Red cloud: the filtered scan placed in the map frame by the estimate.
    PointCloudT::Ptr aligned(new PointCloudT);
    pcl::transformPointCloud(*estimate.filtered, *aligned, estimate.pose.cast<float>());
    viewer->removePointCloud("scan");
    renderPointCloud(viewer, aligned, "scan", Color(1, 0, 0));

    viewer->removeAllShapes();
    drawCar(truth, 0, Color(1, 0, 0), 0.7, viewer);       // simulator vehicle
    drawCar(estimated, 1, Color(0, 1, 0), 0.35, viewer);  // estimate
    const double heading = truth.rotation.yaw;
    const double steered = control.steer * pi / 4 + heading;
    renderRay(viewer,
              Point(truth.position.x + 2 * cos(heading), truth.position.y + 2 * sin(heading), 0),
              Point(truth.position.x + 4 * cos(steered), truth.position.y + 4 * sin(steered), 0),
              "steer", Color(0, 1, 0));

    showText(viewer, "Distance: " + std::to_string(tracker.distance()) + " m", 200, "dist");
    showText(viewer, "Pose error: " + std::to_string(tracker.error()) + " m", 150, "derror");
    showText(viewer, "Max Error: " + std::to_string(tracker.maxError()) + " m", 100, "maxE");
    showText(viewer, std::string("Pose: ") + loc::toString(estimate.status), 250, "status");
    if (!options.label.empty()) showText(viewer, options.label, 300, "label", 1.0, 1.0, 0.0);
    const bool finished = tracker.failed() || tracker.passed();
    if (tracker.failed()) {
      showText(viewer, "Try Again", 50, "eval", 1.0, 0.0, 0.0);
    } else if (tracker.passed()) {
      showText(viewer, "Passed!", 50, "eval", 0.0, 1.0, 0.0);
    }

    viewer->spinOnce();
    applyPendingControls(*vehicle, control);

    if (finished && !reported) {
      reported = true;
      std::cout << (tracker.passed() ? "PASSED" : "FAILED") << ": distance " << tracker.distance()
                << " m, max pose error " << tracker.maxError() << " m" << std::endl;
      if (!options.screenshot_path.empty()) {
        viewer->setCameraPosition(estimated.position.x, estimated.position.y, 60,
                                  estimated.position.x + 1, estimated.position.y + 1, 0, 0, 0, 1);
        viewer->spinOnce(100);
        viewer->saveScreenshot(options.screenshot_path);
      }
      if (options.exit_on_result) break;
    }
  }

  std::cout << "scans " << tracker.samples() << ", mean error " << tracker.meanError()
            << " m, max error " << tracker.maxError() << " m, distance within limit "
            << tracker.verifiedDistance() << " m, dropped scans " << scans.dropped() << std::endl;
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    return run(parseOptions(argc, argv));
  } catch (const std::exception& error) {
    std::cerr << "error: " << error.what() << std::endl;
    return 1;
  }
}
