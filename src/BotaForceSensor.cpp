#include "BotaSample.h"

#include <bota_driver/msg/bota_frame.hpp>
#include <mc_control/GlobalPluginMacros.h>
#include <mc_control/mc_global_controller.h>
#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>

namespace
{
using Clock = std::chrono::steady_clock;
using Message = bota_driver::msg::BotaFrame;

struct ReceivedFrame
{
  Message::ConstSharedPtr message;
  Clock::time_point arrival;
  double transportAge;
};

class BotaForceSensor : public mc_control::GlobalPlugin
{
public:
  ~BotaForceSensor() override
  {
    stop_ = true;
    if(executor_) { executor_->cancel(); }
    if(worker_.joinable()) { worker_.join(); }
    if(context_->is_valid()) { context_->shutdown("Bota subscriber closed"); }
  }

  void init(mc_control::MCGlobalController & controller, const mc_rtc::Configuration & config) override
  {
    sensor_ = config("Sensor", std::string("BotaForceSensor"));
    const std::string frame = config("Frame", std::string("bft_sens_ecat_m8_wrench"));
    const std::string topic = config("Topic", std::string("/bft_sens_ecat_m8/bota_frame"));
    maxAge_ = config("MaxSampleAgeSeconds", 0.01);
    if(!std::isfinite(maxAge_) || maxAge_ <= 0 || !controller.robot().hasForceSensor(sensor_))
      mc_rtc::log::error_and_throw("BotaForceSensor requires a valid sensor and positive sample age");
    frame_ = frame;
    context_->init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("mc_rtc_bota_ingest",
        rclcpp::NodeOptions().context(context_).enable_rosout(false));
    subscription_ = node_->create_subscription<Message>(topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](Message::ConstSharedPtr message) {
          const auto previous = std::atomic_load(&latest_);
          const bool repeated = previous && previous->message->timestamp == message->timestamp;
          const auto arrival = repeated ? previous->arrival : Clock::now();
          const rclcpp::Time stamp(message->wrench.header.stamp, node_->get_clock()->get_clock_type());
          const double transportAge = repeated ? previous->transportAge : (node_->now() - stamp).seconds();
          std::shared_ptr<const ReceivedFrame> next =
              std::make_shared<ReceivedFrame>(ReceivedFrame{message, arrival, transportAge});
          std::atomic_store(&latest_, std::move(next));
        });
    rclcpp::ExecutorOptions options;
    options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(options);
    executor_->add_node(node_);
    worker_ = std::thread([this] {
      while(!stop_ && context_->is_valid()) { executor_->spin_once(std::chrono::milliseconds(10)); }
    });
  }

  void reset(mc_control::MCGlobalController &) override
  {
    std::atomic_store(&latest_, std::shared_ptr<const ReceivedFrame>{});
  }

  void before(mc_control::MCGlobalController & controller) override
  {
    auto & store = controller.controller().datastore();
    if(!store.has(BotaSample::key)) { store.make<BotaSample>(BotaSample::key); }
    auto & status = store.get<BotaSample>(BotaSample::key);
    status = {};
    const auto received = std::atomic_load(&latest_);
    if(!received) { return; }
    const auto & msg = *received->message;
    status.age = received->transportAge + std::chrono::duration<double>(Clock::now() - received->arrival).count();
    status.timestamp = msg.timestamp;
    const auto & f = msg.wrench.wrench.force;
    const auto & t = msg.wrench.wrench.torque;
    const sva::ForceVecd wrench(Eigen::Vector3d(t.x, t.y, t.z), Eigen::Vector3d(f.x, f.y, f.z));
    status.valid = received->transportAge >= 0 && status.age <= maxAge_ && !msg.invalid && !msg.overrange && !msg.raw && !msg.throttled
        && msg.wrench.header.frame_id == frame_ && wrench.vector().allFinite();
    if(status.valid) { controller.setWrenches({{sensor_, wrench}}); }
  }

  void after(mc_control::MCGlobalController &) override {}

  GlobalPluginConfiguration configuration() override { return {true, false, true}; }

private:
  std::string sensor_, frame_;
  double maxAge_ = 0.01;
  std::shared_ptr<const ReceivedFrame> latest_;
  std::atomic<bool> stop_{false};
  rclcpp::Context::SharedPtr context_ = std::make_shared<rclcpp::Context>();
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<Message>::SharedPtr subscription_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread worker_;
};
}

EXPORT_MC_RTC_PLUGIN("BotaForceSensor", BotaForceSensor)
