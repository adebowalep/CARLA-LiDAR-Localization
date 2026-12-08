# CARLA API stand-in (test harness only)

A few headers that imitate the parts of the CARLA 0.9.9 client API used by
`src/main.cpp`, so that the real application and PCL viewer can be built and run
without CARLA. The "vehicle" follows a scripted path in lock step with
`World::Tick`, and the "LiDAR" is `tools/replay_lidar.h`.

**This is not CARLA.** It says nothing about compatibility with LibCarla beyond
type-checking against these imitation signatures, and runs made with it are not
simulator evidence.
