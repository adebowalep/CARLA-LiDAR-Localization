// Imitation of the CARLA client API for the replay harness. See ../README.md.
#pragma once

#include <pcl/io/pcd_io.h>

#include <boost/make_shared.hpp>
#include <boost/shared_ptr.hpp>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

#include "../../../tools/replay_lidar.h"
#include "localization/transforms.h"

namespace carla {
namespace geom {

struct Location {
  float x, y, z;
  Location(float x_ = 0, float y_ = 0, float z_ = 0) : x(x_), y(y_), z(z_) {}
};
struct Rotation {
  float pitch = 0, yaw = 0, roll = 0;
};
struct Transform {
  Location location;
  Rotation rotation;
  Transform() = default;
  explicit Transform(const Location& l) : location(l) {}
};

}  // namespace geom

namespace sensor {
struct SensorData {
  virtual ~SensorData() = default;
  double GetTimestamp() const { return timestamp; }
  double timestamp = 0;
};
namespace data {
struct LidarMeasurement : SensorData {
  loc::Cloud::Ptr points;
  auto begin() const { return points->begin(); }
  auto end() const { return points->end(); }
};
}  // namespace data
}  // namespace sensor

namespace client {

// Scripted world: the vehicle drives along +x at 8 m/s, weaving by 1.5 m. Each
// tick advances 0.1 s and delivers one scan, so runs are repeatable.
struct Simulation {
  std::function<void(boost::shared_ptr<sensor::SensorData>)> listener;
  double time = 0;
  geom::Location spawn{100.0f, 50.0f, 0.0f};  // arbitrary world position

  static Simulation& instance() {
    static Simulation simulation;
    return simulation;
  }
  loc::Pose6 relativePose() const {
    const double speed = 8.0, acceleration = 3.0, ramp = speed / acceleration;
    const double s =
        time < ramp ? 0.5 * acceleration * time * time : 0.5 * speed * ramp + speed * (time - ramp);
    const double k = 2.0 * M_PI / 60.0;
    loc::Pose6 pose;
    pose.x = s;
    pose.y = 0.75 * (1.0 - std::cos(k * s));
    pose.yaw = std::atan(0.75 * k * std::sin(k * s));
    return pose;
  }
  void tick() {
    static loc::replay::ReplayLidar lidar(loadWorld(), loc::replay::LidarModel(), 1);
    time += 0.1;
    if (!listener) return;
    auto measurement = boost::make_shared<sensor::data::LidarMeasurement>();
    measurement->timestamp = time;
    measurement->points = lidar.scan(loc::toMatrix(relativePose()));
    // Report points on CARLA 0.9.9's LiDAR axes, so the client's conversion is run.
    for (auto& point : *measurement->points) {
      const float forward = point.x;
      point.x = point.y;
      point.y = -forward;
      point.z = -point.z;
    }
    listener(measurement);
  }
  static loc::Cloud::ConstPtr loadWorld() {
    const char* path = std::getenv("LOC_STUB_WORLD");
    loc::Cloud::Ptr full(new loc::Cloud), unused(new loc::Cloud), world(new loc::Cloud);
    if (!path || pcl::io::loadPCDFile(path, *full) != 0)
      throw std::runtime_error("set LOC_STUB_WORLD to a point-cloud file");
    loc::replay::splitCloud(*full, 7, unused.get(), world.get());
    return world;
  }
};

class Actor {
 public:
  virtual ~Actor() = default;
  bool Destroy() { return true; }
};

class Vehicle : public Actor {
 public:
  struct Control {
    float throttle = 0, steer = 0, brake = 0;
    bool reverse = false;
  };
  void ApplyControl(const Control&) {}
  geom::Transform GetTransform() const {
    const Simulation& simulation = Simulation::instance();
    const loc::Pose6 pose = simulation.relativePose();
    geom::Transform transform;
    transform.location = geom::Location(simulation.spawn.x + pose.x, simulation.spawn.y + pose.y,
                                        simulation.spawn.z);
    transform.rotation.yaw = static_cast<float>(pose.yaw * 180.0 / M_PI);
    return transform;
  }
};

class Sensor : public Actor {
 public:
  void Listen(std::function<void(boost::shared_ptr<sensor::SensorData>)> callback) {
    Simulation::instance().listener = callback;
  }
  void Stop() { Simulation::instance().listener = nullptr; }
};

struct ActorBlueprint {
  std::string id;
  void SetAttribute(const std::string&, const std::string&) {}
};
struct BlueprintLibrary {
  ActorBlueprint blueprint;
  const BlueprintLibrary* Filter(const std::string&) const { return this; }
  std::size_t size() const { return 20; }
  const ActorBlueprint& operator[](std::size_t) const { return blueprint; }
  const ActorBlueprint* Find(const std::string&) const { return &blueprint; }
};
struct Map {
  std::vector<geom::Transform> GetRecommendedSpawnPoints() const {
    return std::vector<geom::Transform>(2);
  }
};

class World {
 public:
  boost::shared_ptr<BlueprintLibrary> GetBlueprintLibrary() const {
    return boost::make_shared<BlueprintLibrary>();
  }
  boost::shared_ptr<Map> GetMap() const { return boost::make_shared<Map>(); }
  boost::shared_ptr<Actor> SpawnActor(const ActorBlueprint&, const geom::Transform&,
                                      Actor* = nullptr) {
    // The application spawns the vehicle first, then the sensor.
    if (spawned_++ == 0) return boost::make_shared<Vehicle>();
    return boost::make_shared<Sensor>();
  }
  void Tick(std::chrono::seconds) { Simulation::instance().tick(); }

 private:
  int spawned_ = 0;
};

class Client {
 public:
  Client(const std::string&, int) {}
  void SetTimeout(std::chrono::seconds) {}
  World GetWorld() const { return World(); }
};

}  // namespace client
}  // namespace carla
