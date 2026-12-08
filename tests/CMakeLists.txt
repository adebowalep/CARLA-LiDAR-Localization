find_package(GTest REQUIRED)

add_executable(loc_tests
  test_transforms.cpp
  test_preprocessing.cpp
  test_motion_predictor.cpp
  test_registration.cpp
  test_localizer.cpp
  test_support.cpp)
target_link_libraries(loc_tests replay GTest::GTest GTest::Main)
target_compile_definitions(loc_tests PRIVATE
  LOC_MAP_PATH="${PROJECT_SOURCE_DIR}/maps/map.pcd"
  LOC_SCAN_PATH="${CMAKE_CURRENT_SOURCE_DIR}/data/carla_scan.pcd"
  LOC_CONFIG_PATH="${PROJECT_SOURCE_DIR}/config/default.cfg")
add_test(NAME loc_tests COMMAND loc_tests)
