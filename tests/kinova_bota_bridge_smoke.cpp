#include "../src/BotaSample.h"
#include <bota_driver/msg/bota_frame.hpp>
#include <mc_control/mc_global_controller.h>
#include <mc_rtc/path.h>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <thread>

int main(int argc, char ** argv)
{
  if(argc != 2) { throw std::runtime_error("Expected plugin library path"); }
  namespace fs = std::filesystem;
  const auto dir = fs::path(mc_rtc::make_temporary_path("bota-bridge-test"));
  struct Cleanup { fs::path path; ~Cleanup() { fs::remove_all(path); } } cleanup{dir};
  fs::create_directories(dir / "etc");
  fs::create_symlink(fs::absolute(argv[1]), dir / "BotaForceSensor.so");
  const std::string topic = "/" + dir.filename().string() + "/wrench";
  std::string rosTopic = topic;
  std::replace(rosTopic.begin(), rosTopic.end(), '-', '_');
  {
    std::ofstream plugin(dir / "etc/BotaForceSensor.yaml");
    plugin << "Topic: " << rosTopic << "\nMaxSampleAgeSeconds: 0.02\n";
    std::ofstream config(dir / "mc_rtc.yaml");
    config << "MainRobot: KinovaBota\nEnabled: HalfSitPose\nTimestep: 0.001\n"
           << "Plugins: [BotaForceSensor]\nClearGlobalPluginPath: true\nGlobalPluginPaths: [" << dir.string()
           << "]\nLog: false\nGUIServer: {Enable: false}\n";
  }
  mc_control::MCGlobalController global(mc_control::MCGlobalController::GlobalConfiguration(
      (dir / "mc_rtc.yaml").string(), nullptr, true));
  std::vector<double> q;
  for(const auto & joint : global.robot().refJointOrder()) { q.push_back(global.robot().q()[global.robot().jointIndexByName(joint)][0]); }
  global.init(q);
  global.running = false; // The bridge must work while robot control is idle.
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("bota_bridge_test");
  auto publisher = node->create_publisher<bota_driver::msg::BotaFrame>(rosTopic, rclcpp::SensorDataQoS());
  auto sample = [&]() -> const BotaSample & { return global.controller().datastore().get<BotaSample>(BotaSample::key); };
  bota_driver::msg::BotaFrame frame;
  frame.wrench.header.frame_id = "bft_sens_ecat_m8_wrench";
  frame.wrench.wrench.force.z = -3.0;
  const auto send = [&]() {
    frame.wrench.header.stamp = node->now();
    publisher->publish(frame);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    global.run();
  };
  global.run();
  if(sample().valid) { throw std::runtime_error("Bota data valid before receiving a frame"); }
  for(int tick = 0; tick < 1000 && !sample().valid; ++tick) { ++frame.timestamp; send(); }
  if(!sample().valid || global.robot().forceSensor("BotaForceSensor").force().z() != -3.0)
    throw std::runtime_error("ROS Bota bridge failed to inject the incoming wrench");
  // Repeated timestamps must age out even if a publisher continues to send.
  for(int tick = 0; tick < 30; ++tick) { send(); }
  if(sample().valid) { throw std::runtime_error("Repeated sensor frame was treated as fresh"); }
  frame.overrange = true;
  for(int tick = 0; tick < 10; ++tick) { ++frame.timestamp; send(); }
  if(sample().valid) { throw std::runtime_error("Overrange sensor measurement was accepted"); }
  frame.overrange = false;
  for(int tick = 0; tick < 100 && !sample().valid; ++tick) { ++frame.timestamp; send(); }
  if(!sample().valid) { throw std::runtime_error("Valid Bota stream did not recover"); }
  rclcpp::shutdown();
}
