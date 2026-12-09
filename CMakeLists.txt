cmake_minimum_required(VERSION 3.10)
project(CarlaLidarLocalization CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(LOC_BUILD_TESTS "Build unit and synthetic registration tests" ON)
option(LOC_REQUIRE_TESTS "Fail to configure if the tests cannot be built" OFF)
option(LOC_REPLAY_HARNESS "Build src/main.cpp against the imitation CARLA API in tests/carla_stub" OFF)

find_package(PCL 1.8 REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

# Portable localization library: depends on PCL and Eigen only.
add_library(localization STATIC
  src/localization/config.cpp
  src/localization/evaluation.cpp
  src/localization/localizer.cpp
  src/localization/motion_predictor.cpp
  src/localization/registration.cpp
  src/localization/scan_buffer.cpp
  src/localization/transforms.cpp
  src/preprocessing/preprocessing.cpp)
target_include_directories(localization PUBLIC ${PROJECT_SOURCE_DIR}/include)
target_compile_options(localization PRIVATE -Wall -Wextra)
find_package(Threads REQUIRED)
target_link_libraries(localization PUBLIC ${PCL_LIBRARIES} Threads::Threads)

add_library(replay STATIC tools/replay_lidar.cpp)
target_include_directories(replay PUBLIC ${PROJECT_SOURCE_DIR}/tools)
target_link_libraries(replay PUBLIC localization)

add_executable(loc_benchmark tools/benchmark.cpp)
target_link_libraries(loc_benchmark replay)

if(LOC_REQUIRE_TESTS AND NOT LOC_BUILD_TESTS)
  message(FATAL_ERROR "LOC_REQUIRE_TESTS needs LOC_BUILD_TESTS")
endif()
if(LOC_BUILD_TESTS)
  find_package(GTest QUIET)
  if(GTEST_FOUND)
    enable_testing()
    add_subdirectory(tests)
  elseif(LOC_REQUIRE_TESTS)
    message(FATAL_ERROR "GoogleTest not found (apt-get install libgtest-dev)")
  else()
    message(WARNING "GoogleTest not found: tests are not built (apt-get install libgtest-dev)")
  endif()
endif()

# The simulator client needs the course's prebuilt LibCarla (see docs/setup.md).
set(CARLALIB_DIR ${PROJECT_SOURCE_DIR}/libcarla-install/lib)
if(EXISTS ${CARLALIB_DIR}/libcarla_client.a)
  set(carla_libs
    ${CARLALIB_DIR}/libboost_filesystem.a ${CARLALIB_DIR}/libboost_program_options.a
    ${CARLALIB_DIR}/libboost_python38.a ${CARLALIB_DIR}/libboost_system.a
    ${CARLALIB_DIR}/libcarla_client.a ${CARLALIB_DIR}/librpc.a
    ${CARLALIB_DIR}/libDebugUtils.a ${CARLALIB_DIR}/libDetour.a
    ${CARLALIB_DIR}/libDetourCrowd.a ${CARLALIB_DIR}/libDetourTileCache.a
    ${CARLALIB_DIR}/libRecast.a)
  add_executable(cloud_loc src/main.cpp src/helper.cpp)
  target_include_directories(cloud_loc PRIVATE
    libcarla-install/include libcarla-install/include/system third_party/rpclib/include
    ${PCL_INCLUDE_DIRS})
  target_compile_options(cloud_loc PRIVATE -pthread -fPIC)
  target_compile_definitions(cloud_loc PRIVATE NDEBUG)
  # Link flags as in the starter build.
  set_property(TARGET cloud_loc APPEND_STRING PROPERTY
    LINK_FLAGS " -pthread -Wl,-Bstatic -lboost_filesystem -Wl,-Bdynamic")
  target_link_libraries(cloud_loc localization ${PCL_LIBRARIES} ${carla_libs})
  set_target_properties(cloud_loc PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
else()
  message(STATUS "libcarla-install/ not found: skipping the cloud_loc simulator target")
endif()

# The real application driven by a scripted vehicle and synthetic LiDAR. Not CARLA.
if(LOC_REPLAY_HARNESS)
  add_executable(cloud_loc_harness src/main.cpp src/helper.cpp)
  target_include_directories(cloud_loc_harness PRIVATE tests/carla_stub ${PCL_INCLUDE_DIRS})
  target_link_libraries(cloud_loc_harness replay ${PCL_LIBRARIES})
endif()
