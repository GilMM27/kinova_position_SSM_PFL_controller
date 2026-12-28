cmake_minimum_required(VERSION 3.20)
project(KinovaPositionSSMPFLController LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CXX_DISABLE_WERROR 1)

find_package(mc_rtc REQUIRED)
find_package(human_robot_distance_api 2 CONFIG REQUIRED)
option(WITH_SMPLH_CONTACT_LOGGING "Log SMPL-H contact and torque estimates" OFF)
if(WITH_SMPLH_CONTACT_LOGGING)
  find_path(SMPLH_CONTACT_INCLUDE_DIR mc_mujoco/SmplhContactForces.h REQUIRED)
endif()

option(WITH_BOTA_HARDWARE "Build the Bota EtherCAT impact experiment and ROS bridge" OFF)
if(WITH_BOTA_HARDWARE)
  find_package(rclcpp REQUIRED)
  find_package(bota_driver REQUIRED)
  find_package(Threads REQUIRED)
endif()

add_subdirectory(src)

set(AROBASE "@")
configure_file(etc/KinovaPositionSSMPFLController.in.yaml
  "${CMAKE_CURRENT_BINARY_DIR}/etc/KinovaPositionSSMPFLController.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/KinovaPositionSSMPFLController.yaml"
  DESTINATION "${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}/etc")

option(BUILD_TESTING "Build tests that require the Kinova robot module" OFF)
include(CTest)
if(BUILD_TESTING)
  add_executable(kinova_position_ssm_pfl_smoke_test
    tests/kinova_position_ssm_pfl_smoke.cpp)
  target_link_libraries(kinova_position_ssm_pfl_smoke_test PRIVATE
    KinovaPositionSSMPFLController mc_rtc::mc_control)
  add_test(NAME kinova_position_ssm_pfl_smoke
    COMMAND kinova_position_ssm_pfl_smoke_test
      "${CMAKE_CURRENT_SOURCE_DIR}/examples/ssm_pfl_example.yaml")
  add_test(NAME kinova_position_ssm_pfl_crb_smoke
    COMMAND kinova_position_ssm_pfl_smoke_test
      "${CMAKE_CURRENT_SOURCE_DIR}/examples/ssm_pfl_example.yaml" crb)
  if(WITH_BOTA_HARDWARE)
    add_executable(kinova_bota_impact_smoke_test tests/kinova_bota_impact_smoke.cpp)
    target_link_libraries(kinova_bota_impact_smoke_test PRIVATE KinovaPositionSSMPFLController mc_rtc::mc_control)
    add_test(NAME kinova_bota_impact_smoke COMMAND kinova_bota_impact_smoke_test)
    add_executable(kinova_bota_bridge_smoke_test tests/kinova_bota_bridge_smoke.cpp)
    target_link_libraries(kinova_bota_bridge_smoke_test PRIVATE mc_rtc::mc_control rclcpp::rclcpp ${bota_driver_TARGETS})
    add_test(NAME kinova_bota_bridge_smoke COMMAND kinova_bota_bridge_smoke_test $<TARGET_FILE:BotaForceSensor>)
    set_tests_properties(kinova_bota_bridge_smoke PROPERTIES TIMEOUT 20)
  endif()
  set_tests_properties(kinova_position_ssm_pfl_smoke kinova_position_ssm_pfl_crb_smoke PROPERTIES
    ENVIRONMENT "LD_LIBRARY_PATH=${CMAKE_CURRENT_BINARY_DIR}/src:$ENV{LD_LIBRARY_PATH}")
endif()
