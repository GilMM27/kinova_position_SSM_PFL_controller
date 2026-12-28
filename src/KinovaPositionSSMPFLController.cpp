#include "KinovaPositionSSMPFLController.h"

#include <chrono>
#include <mc_rtc/gui/Button.h>
#include <mc_rtc/gui/Robot.h>
#include <mc_rtc/gui/NumberInput.h>
#ifdef WITH_SMPLH_CONTACT_LOGGING
#  include <mc_mujoco/SmplhContactForces.h>
#endif

#include <mc_rbdyn/RobotLoader.h>
#ifdef WITH_BOTA_HARDWARE
#include "BotaSample.h"
#include <sch/S_Object/S_Cylinder.h>
#endif
#include <mc_rbdyn/SCHAddon.h>
#include <mc_rtc/gui/Label.h>
#include <mc_rtc/gui/plot.h>
#include <RBDyn/MultiBodyConfig.h>
#include <RBDyn/Jacobian.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <limits>
#include <map>
#include <optional>
#include <utility>

namespace
{
const std::array<const char *, 14> regions = {{"head", "torso", "left_upper_arm", "left_forearm", "left_hand",
                                               "right_upper_arm", "right_forearm", "right_hand", "left_thigh",
                                               "left_lower_leg", "left_foot", "right_thigh", "right_lower_leg",
                                               "right_foot"}};
const std::array<const char *, 7> links = {{"joint_1", "joint_2", "joint_3", "joint_4",
                                            "joint_5", "joint_6", "joint_7"}};

// This controller uses the FSM base for its solver setup but runs no FSM states.
mc_rtc::Configuration managedConfig(const mc_rtc::Configuration & config)
{
  mc_rtc::Configuration managed;
  managed.load(config);
  if(managed.has("Managed") && !managed("Managed", false))
    mc_rtc::log::error_and_throw("KinovaPositionSSMPFLController requires Managed: true");
  if(!managed.has("Managed")) managed.add("Managed", true);
  return managed;
}
} // namespace

KinovaPositionSSMPFLController::KinovaPositionSSMPFLController(
    mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, managedConfig(config), Backend::TVM)
{
  // Match the sweep controller's TVM dynamics and collision setup. Replace
  // the FSM idle posture with a weak, independently weighted posture task.
  loadRobot(mc_rbdyn::RobotLoader::get_robot_module("env/ground"), "ground");
  config("JointVelocityPercent", jointVelocityPercent_);
  if(!std::isfinite(jointVelocityPercent_) || jointVelocityPercent_ <= 0 || jointVelocityPercent_ > 1)
    mc_rtc::log::error_and_throw("JointVelocityPercent must be in (0, 1]");
  solver().removeConstraintSet(dynamicsConstraint);
  dynamicsConstraint = mc_rtc::unique_ptr<mc_solver::DynamicsConstraint>(
      new mc_solver::DynamicsConstraint(robots(), 0, {0.1, 0.01, 0.0, 1.2, 100.0}, jointVelocityPercent_, true));
  solver().addConstraintSet(dynamicsConstraint);
  selfCollisionConstraint->setCollisionsDampers(solver(), {1.2, 70.0});
  auto idlePosture = getPostureTask(robot().name());
  if(!idlePosture) mc_rtc::log::error_and_throw("Kinova position controller requires an actuated robot");
  solver().removeTask(idlePosture);
  solver().setContacts({});

  // Position task which drives the robot's end effector to meet with the GUI target.
  double positionWeight = 5.0;
  double positionStiffness = 2.0;
  if(config.has("PositionTask"))
  {
    const auto taskConfig = config("PositionTask");
    taskConfig("Weight", positionWeight);
    taskConfig("Stiffness", positionStiffness);
  }
  if(!std::isfinite(positionWeight) || positionWeight <= 0)
    mc_rtc::log::error_and_throw("PositionTask.Weight must be a positive finite value");
  if(!std::isfinite(positionStiffness) || positionStiffness <= 0)
    mc_rtc::log::error_and_throw("PositionTask.Stiffness must be a positive finite value");
  // PositionTask supplies its own draggable GUI target. Its constructor uses
  // critical damping for the configured stiffness.
  impactMode_ = config.has("SensorImpact");
  if(impactMode_)
  {
    const std::string source = config("SensorImpact")("Source", std::string("Simulation"));
    if(source != "Simulation" && source != "Bota")
      mc_rtc::log::error_and_throw("SensorImpact.Source must be Simulation or Bota");
    hardwareImpact_ = source == "Bota";
#ifndef WITH_BOTA_HARDWARE
    if(hardwareImpact_) mc_rtc::log::error_and_throw("Bota impact requires WITH_BOTA_HARDWARE");
#endif
#ifndef WITH_SMPLH_CONTACT_LOGGING
    if(!hardwareImpact_) mc_rtc::log::error_and_throw("Simulation impact requires WITH_SMPLH_CONTACT_LOGGING");
#endif
  }
#ifdef WITH_SENSOR_IMPACT
  if (impactMode_) {
    auto cfg = config("SensorImpact");
    auto &x = impact_;
    x.region = cfg("Region", std::string("right_hand"));
    x.body = cfg("Body", std::string(hardwareImpact_ ? "bft_sens_ecat_m8_wrench" : "bracelet_link"));
    x.link = cfg("Link", std::string("joint_7"));
    x.offset = cfg("Point", hardwareImpact_ ? Eigen::Vector3d::Zero().eval() : Eigen::Vector3d(0, 0, -.061525));
    if (cfg.has("Speed") || cfg.has("Overrun"))
      throw std::runtime_error("Replace SensorImpact Speed and Overrun with TargetPenetration in metres");
    cfg("Clearance", x.clearance);
    cfg("TargetPenetration", x.penetration);
    cfg("PositionTolerance", x.positionTolerance);
    x.pauseBeforeApproach = cfg("PauseBeforeApproach", false);
    if (!std::isfinite(x.positionTolerance) || x.positionTolerance <= 0)
      throw std::runtime_error("SensorImpact.PositionTolerance must be positive and finite");
    if (!(x.clearance > 0 && x.penetration > 0 &&
          std::isfinite(x.clearance + x.penetration)) ||
        !x.offset.allFinite())
      throw std::runtime_error("Invalid impact trajectory");
    auto &frame = robot().makeFrame("ImpactPoint", robot().frame(x.body),
                                    sva::PTransformd(x.offset));
    positionTask_ = std::make_shared<mc_tasks::PositionTask>(
        frame, positionStiffness, positionWeight);
    gui()->addElement(
        {"SensorImpact"},
        mc_rtc::gui::Label("Trial",
                           [this]() {
                             return impact_.state + " " + impact_.region + "/" +
                                    impact_.body;
                           }),
        mc_rtc::gui::NumberInput("Pre-impact clearance (m)", [this]() { return impact_.clearance; },
          [this](double value) {
            if (impact_.state == "Rest" && !hardwareImpact_ && std::isfinite(value) && value > 0)
              impact_.clearance = value;
          }),
        mc_rtc::gui::NumberInput("Target penetration (m)", [this]() { return impact_.penetration; },
          [this](double value) {
            if (impact_.state == "Rest" && !hardwareImpact_ && std::isfinite(value) && value > 0)
              impact_.penetration = value;
          }),
        mc_rtc::gui::NumberInput("Position tolerance (m)", [this]() { return impact_.positionTolerance; },
          [this](double value) {
            if (impact_.state == "Rest" && !hardwareImpact_ && std::isfinite(value) && value > 0)
              impact_.positionTolerance = value;
          }),
        mc_rtc::gui::Button("Start",
                            [this]() {
                              if (impact_.state == "Rest" &&
                                  impact_.fixture.enabled
#ifdef WITH_BOTA_HARDWARE
                                  && (!hardwareImpact_ || hardware_.ready)
#endif
                                  ) {
                                ++impact_.trial;
                                impact_.enter("PreImpact");
                              }
                            }),
        mc_rtc::gui::Button("Continue to Approach",
                            [this]() {
#ifdef WITH_BOTA_HARDWARE
                              if (!hardwareImpact_ || (hardware_.ready && hardwareAligned()))
#endif
                                impact_.releaseApproach();
                            }),
        mc_rtc::gui::Button("Abort", [this]() { impact_.fault(); }),
        mc_rtc::gui::Button("Reset", [this]() {
          if (impact_.state == "Complete")
            impact_.enter("Rest");
        }));
    logger().addLogEntry("Impact_state", [this]() { return impact_.state; });
    logger().addLogEntry("Impact_trial", [this]() { return impact_.trial; });
    logger().addLogEntry("Impact_time", [this]() { return impact_.stamp; });
    logger().addLogEntry("Impact_mass", [this]() { return impact_.mass; });
    logger().addLogEntry("Impact_velocity",
                         [this]() { return impact_.velocity; });
    logger().addLogEntry("Impact_limit", [this]() { return impact_.limit; });
    logger().addLogEntry("Impact_displacement",
                         [this]() { return impact_.fixture.displacement; });
    logger().addLogEntry("Impact_spring",
                         [this]() { return impact_.fixture.spring; });
    logger().addLogEntry("Impact_damping",
                         [this]() { return impact_.fixture.damping; });
    logger().addLogEntry("Impact_contacts",
                         [this]() { return impact_.fixture.contacts; });
    logger().addLogEntry("Impact_region", [this]() { return impact_.region; });
    logger().addLogEntry("Impact_link", [this]() { return impact_.link; });
    logger().addLogEntry("Impact_clearance", [this]() { return impact_.clearance; });
    logger().addLogEntry("Impact_penetration", [this]() { return impact_.penetration; });
    logger().addLogEntry("Impact_position_tolerance", [this]() { return impact_.positionTolerance; });
    logger().addLogEntry("Impact_binding", [this]() { return impact_.binding; });
    logger().addLogEntry("Impact_target", [this]() { return impact_.target; });

  } else
#else
  if (impactMode_)
    throw std::runtime_error("SensorImpact is unavailable in this build");
#endif
    positionTask_ = std::make_shared<mc_tasks::PositionTask>(
        "tool_frame", robots(), robot().robotIndex(), positionStiffness,
        positionWeight);
  positionTask_->name("KinovaToolPosition");
  solver().addTask(positionTask_);
  if(!impactMode_)
  {
    // Move the existing Cartesian target in world axes without numeric entry.
    const auto jog = [this](const Eigen::Vector3d & delta)
    {
      return [this, delta]() { positionTask_->position((positionTask_->position() + delta).eval()); };
    };
    constexpr double step = 0.05;
    gui()->addElement({"Tool goal"},
                      mc_rtc::gui::Button("+X (5 cm)", jog(Eigen::Vector3d(step, 0, 0))),
                      mc_rtc::gui::Button("-X (5 cm)", jog(Eigen::Vector3d(-step, 0, 0))),
                      mc_rtc::gui::Button("+Y (5 cm)", jog(Eigen::Vector3d(0, step, 0))),
                      mc_rtc::gui::Button("-Y (5 cm)", jog(Eigen::Vector3d(0, -step, 0))),
                      mc_rtc::gui::Button("+Z (5 cm)", jog(Eigen::Vector3d(0, 0, step))),
                      mc_rtc::gui::Button("-Z (5 cm)", jog(Eigen::Vector3d(0, 0, -step))));
  }

  // Posture task which avoids the robot from continiuosly spinning when the goal has been reached.
  double postureWeight = 0.1;
  double postureStiffness = 1.0;
  if(config.has("PostureTask"))
  {
    const auto taskConfig = config("PostureTask");
    taskConfig("Weight", postureWeight);
    taskConfig("Stiffness", postureStiffness);
  }
  if(!std::isfinite(postureWeight) || postureWeight <= 0)
    mc_rtc::log::error_and_throw("PostureTask.Weight must be a positive finite value");
  if(!std::isfinite(postureStiffness) || postureStiffness <= 0)
    mc_rtc::log::error_and_throw("PostureTask.Stiffness must be a positive finite value");
  postureTask_ = std::make_shared<mc_tasks::PostureTask>(solver(), robot().robotIndex(),
                                                         postureStiffness, postureWeight);
  postureTask_->name("KinovaPreferredPosture");
  solver().addTask(postureTask_);
  datastore().make<std::string>("ControlMode", "Position");
  datastore().make_call("getPostureTask", [this]() -> mc_tasks::PostureTaskPtr { return postureTask_; });
  gui()->addElement({"MeasuredRobots"}, mc_rtc::gui::Robot(robot().name(), [this]() -> const mc_rbdyn::Robot &
  {
    return outputRealRobot();
  }));

  for(const auto & constraint : constraints_)
  {
    auto ssmPfl = std::dynamic_pointer_cast<mc_solver::SSMPFLConstraint>(constraint);
    if(ssmPfl)
    {
      if(safetyConstraint_) mc_rtc::log::error_and_throw("Kinova requires exactly one ssmPfl constraint");
      safetyConstraint_ = std::move(ssmPfl);
    }
  }
  if(!config.has("SSMPFL")) mc_rtc::log::error_and_throw("Missing SSMPFL input configuration");
  const auto safety = config("SSMPFL");
  if(!safetyConstraint_) mc_rtc::log::error_and_throw("Kinova requires one ssmPfl constraint");
  const auto & parameters = safetyConstraint_->regions();
#ifdef WITH_BOTA_HARDWARE
  if(hardwareImpact_) { configureHardwareImpact(config("SensorImpact")); }
#endif
  const auto regionCount = impactMode_ ? 1 : parameters.size();
  if(safetyConstraint_->pairs().size() != regionCount * links.size())
    mc_rtc::log::error_and_throw("Kinova requires the configured SSM+PFL region/link pairs");
  if(!impactMode_ && safety.has("HumanConvexes"))
  {
    const auto hulls = static_cast<std::map<std::string, std::vector<std::string>>>(safety("HumanConvexes"));
    if(!safety.has("HumanRobot") || hulls.empty())
      mc_rtc::log::error_and_throw("HumanConvexes requires HumanRobot and at least one region");
    for(const auto & [region, names] : hulls)
    {
      if(!parameters.count(region)) mc_rtc::log::error_and_throw("Missing SSM+PFL parameter row for {}", region);
      if(names.empty()) mc_rtc::log::error_and_throw("No human collision hull for {}", region);
    }
    for(const auto & [region, values] : parameters)
      if(!hulls.count(region)) mc_rtc::log::error_and_throw("No human collision hull for {}", region);
  }
  else if(!impactMode_ && safety.has("HumanRobot"))
  {
    if(parameters.size() != regions.size()) mc_rtc::log::error_and_throw("Incorrect SMPL-H region count");
    for(const auto * name : regions)
      if(!parameters.count(name)) mc_rtc::log::error_and_throw("Missing SSM+PFL region {}", name);
  }
  for(const auto * link : links)
    if(std::none_of(safetyConstraint_->pairs().begin(), safetyConstraint_->pairs().end(),
                    [link](const auto & pair) { return pair.second == link; }))
      mc_rtc::log::error_and_throw("Missing SSM+PFL link {}", link);
  safety("MaxSampleAgeSeconds", maxSampleAge_);
  if (!impactMode_ && safety.has("HumanRobot")) {
    configureConvexDistances(safety("HumanRobot"), safety);
  }
  safety("MaxModelWitnessErrorM", maxModelWitnessError_);
  if(!std::isfinite(maxSampleAge_) || maxSampleAge_ <= 0
     || !std::isfinite(maxModelWitnessError_) || maxModelWitnessError_ <= 0)
    mc_rtc::log::error_and_throw("Invalid SSMPFL tolerance");
  logger().addLogEntry("SMPLH_selected_point_observer_force_N", [this]() { return selectedObserverForceN_; });
#ifdef WITH_SMPLH_CONTACT_LOGGING
  for(size_t i = 0; i < smplh_contact::regions.size(); ++i)
  {
    if (!safetyConstraint_->regions().count(smplh_contact::regions[i]))
      continue;
    regionLimitN_[i] = safetyConstraint_->regions().at(smplh_contact::regions[i]).forceMaxN;
    const std::string prefix = std::string("SMPLH_") + smplh_contact::regions[i] + "_";
    logger().addLogEntry(prefix + "positive_normal_sum_N", [this, i]() { return regionNormalN_[i]; });
    logger().addLogEntry(prefix + "positive_normal_peak_N", [this, i]() { return regionPeakN_[i]; });
    logger().addLogEntry(prefix + "ForceMaxN", [this, i]() { return regionLimitN_[i]; });
    logger().addLogEntry(prefix + "exceeded", [this, i]() { return regionExceeded_[i]; });
    logger().addLogEntry(prefix + "peak_exceeded", [this, i]() { return regionPeakN_[i] > regionLimitN_[i]; });
  }
  logger().addLogEntry("SMPLH_selected_point_torque_force_N", [this]() { return selectedTorqueForceN_; });
  logger().addLogEntry("SMPLH_selected_point_mujoco_force_N", [this]() { return selectedMujocoForceN_; });
  logger().addLogEntry("SMPLH_selected_point_force_difference_N", [this]() { return selectedForceDifferenceN_; });
  logger().addLogEntry("SMPLH_selected_point_force_valid", [this]() { return selectedPointForceValid_; });
  logger().addLogEntry("SMPLH_selected_point_ForceMaxN", [this]() {
    if(selectedPointForceValid_ && selectedForceRegion_ >= 0
       && static_cast<size_t>(selectedForceRegion_) < regionLimitN_.size())
      return regionLimitN_[static_cast<size_t>(selectedForceRegion_)];
    if(contactSelection_.valid && contactSelection_.region < regionLimitN_.size())
      return regionLimitN_[contactSelection_.region];
    return std::numeric_limits<double>::quiet_NaN();
  });
  logger().addLogEntry("SMPLH_selected_point_contact_distance_m", [this]() { return selectedContactPointDistanceM_; });
  logger().addLogEntry("SMPLH_selected_point_region_index", [this]() {
    return static_cast<double>(selectedForceRegion_);
  });
  logger().addLogEntry("SMPLH_force_sample_available", [this]() { return forceSampleAvailable_; });
  logger().addLogEntry("SMPLH_external_joint_torque_norm_Nm", [this]() { return externalJointTorqueNormNm_; });
  logger().addLogEntry("SMPLH_external_torque_feedback_enabled", [this]() { return externalTorqueFeedback_; });
  logger().addLogEntry("SMPLH_high_pass_compensation_enabled", [this]() { return highPassCompensation_; });
#endif

  gui()->addElement({"SSM+PFL"},
                    mc_rtc::gui::Label("State", [this]() {
                      return fallback_ ? std::string("Paused: ") + fallbackReason_ : std::string("QP running");
                    }),
                    mc_rtc::gui::Label("Active pairs", [this]() { return std::to_string(activePairs_); }),
                    mc_rtc::gui::Label("Limiting pair", [this]() { return limitingPair_; }),
                    mc_rtc::gui::Label("Closest pair in speed plot", [this]() { return speedPlot_.pair; }),
                    mc_rtc::gui::Label("Closest clearance (m)", [this]() {
                      return speedPlot_.valid ? std::to_string(speedPlot_.distance) : std::string("unavailable");
                    }),
                    mc_rtc::gui::Label("Limiting robot speed allowance (m/s)", [this]() {
                      return limitingPair_ == "none" ? std::string("unavailable")
                                                      : std::to_string(limitingSpeed_);
                    }),
                    mc_rtc::gui::Label("Sample age (s)", [this]() { return std::to_string(sampleAge_); }));
  addSpeedPlot();
  logger().addLogEntry("SSMPFL_active_pairs", [this]() { return activePairs_; });
  logger().addLogEntry("SSMPFL_fallback", [this]() { return fallback_; });
  logger().addLogEntry("SSMPFL_solver_success", [this]() { return solverSuccess_; });
  logger().addLogEntry("SSMPFL_sample_age_seconds", [this]() { return sampleAge_; });
  logger().addLogEntry("SSMPFL_limiting_pair", [this]() { return limitingPair_; });
  logger().addLogEntry("SSMPFL_fallback_reason", [this]() { return fallbackReason_; });
  logger().addLogEntry("SSMPFL_closest_pair", [this]() { return speedPlot_.pair; });
  logger().addLogEntry("SSMPFL_closest_distance_m", [this]() {
    return speedPlot_.valid ? speedPlot_.distance : std::numeric_limits<double>::quiet_NaN();
  });
  logger().addLogEntry("SSMPFL_closest_relative_speed_mps", [this]() {
    return speedPlot_.valid ? speedPlot_.current - speedPlot_.humanApproach
                            : std::numeric_limits<double>::quiet_NaN();
  });
  logger().addLogEntry("SSMPFL_closest_relative_speed_limit_mps", [this]() {
    return speedPlot_.valid ? speedPlot_.limit - speedPlot_.humanApproach
                            : std::numeric_limits<double>::quiet_NaN();
  });
  logger().addLogEntry("SSMPFL_closest_sampled_relative_speed_mps", [this]() {
    return speedPlot_.valid ? speedPlot_.sampled - speedPlot_.humanApproach
                            : std::numeric_limits<double>::quiet_NaN();
  });
  logger().addLogEntry("SSMPFL_closest_predicted_relative_speed_mps", [this]() {
    return speedPlot_.valid ? speedPlot_.predicted - speedPlot_.humanApproach
                            : std::numeric_limits<double>::quiet_NaN();
  });
}

KinovaPositionSSMPFLController::~KinovaPositionSSMPFLController() = default;

void KinovaPositionSSMPFLController::addSpeedPlot()
{
  // A single plot follows the geometrically closest pair as snapshots change.
  const auto plotValue = [](bool valid, double value) {
    return valid ? value : std::numeric_limits<double>::quiet_NaN();
  };
  gui()->addPlot("SSM+PFL closest robot approach speed (m/s)",
                 mc_rtc::gui::plot::X("simulation time (s)", [this]() { return time_; }),
                 mc_rtc::gui::plot::Y("Current model robot approach", [this, plotValue]() {
                   return plotValue(speedPlot_.valid, speedPlot_.current);
                 }, mc_rtc::gui::Color::Blue, mc_rtc::gui::plot::Style::Solid),
                 mc_rtc::gui::plot::Y("QP next robot approach", [this, plotValue]() {
                   return plotValue(speedPlot_.valid, speedPlot_.predicted);
                 }, mc_rtc::gui::Color::Green, mc_rtc::gui::plot::Style::Solid),
                 mc_rtc::gui::plot::Y("Sampled MuJoCo robot approach (delayed)", [this, plotValue]() {
                   return plotValue(speedPlot_.valid, speedPlot_.sampled);
                 }, mc_rtc::gui::Color::Magenta, mc_rtc::gui::plot::Style::Solid),
                 mc_rtc::gui::plot::Y("Speed limit", [this, plotValue]() {
                   return plotValue(speedPlot_.valid, speedPlot_.limit);
                 }, mc_rtc::gui::Color::Red, mc_rtc::gui::plot::Style::Solid));
}

void KinovaPositionSSMPFLController::reset(const mc_control::ControllerResetData & data)
{
  mc_control::fsm::Controller::reset(data);
  // The joint damper enforces a safety distance of 1% of each finite joint
  // range. Do not start cyclic control from a posture requiring correction.
  for(const auto & name : robot().refJointOrder())
  {
    const auto j = robot().jointIndexByName(name);
    const double q = robot().q()[j][0];
    const double lower = robot().ql()[j][0];
    const double upper = robot().qu()[j][0];
    const double margin = std::isfinite(lower) && std::isfinite(upper) ? 0.01 * (upper - lower) : 0.0;
    if(!std::isfinite(q) || q < lower + margin || q > upper - margin)
      mc_rtc::log::error_and_throw("Kinova startup: {} at {:.4f} rad is outside the joint damper range [{:.4f}, {:.4f}] rad. Move the arm within this range using high-level control before starting mc_kortex.",
                                   name, q, lower + margin, upper - margin);
  }
  // Start without a commanded jump, even after a MuJoCo reset.
  positionTask_->reset();
  initialPosition_ = positionTask_->position();
  awaitingPositionTarget_ = !impactMode_ && (humanName_.empty() || std::getenv("SMPL_NLF_HARDWARE"));
  postureTask_->posture(robot().q());
#ifdef WITH_SENSOR_IMPACT
  if (impactMode_) {
    rest_ = robot().q();
    impact_.home = impact_.target = positionTask_->position();
    impact_.enter("Rest");
    impact_.stamp = -1;
    impact_.fixture = {};
#ifdef WITH_BOTA_HARDWARE
    if(hardwareImpact_)
    {
      hardware_.orientationTask->reset();
      hardware_.homeOrientation = hardware_.orientationTask->orientation();
      const auto homeWorld = hardware_.homeOrientation.transpose();
      const Eigen::Quaterniond align = Eigen::Quaterniond::FromTwoVectors(homeWorld.col(2), hardware_.axis);
      hardware_.impactOrientation = (align.toRotationMatrix() * homeWorld).transpose();
      hardware_.ready = hardware_.contact = false;
      hardware_.readyTime = 0;
    }
#endif
  }
#endif
  safetyConstraint_->clear();
  time_ = 0;
  sampleAge_ = 0;
  fallback_ = false;
  solverSuccess_ = true;
  activePairs_ = 0;
  limitingSpeed_ = 0;
  limitingPair_ = "none";
  fallbackReason_.clear();
  speedPlot_ = SpeedPlotSample{};
  selectedObserverForceN_ = std::numeric_limits<double>::quiet_NaN();
#ifdef WITH_SMPLH_CONTACT_LOGGING
  regionNormalN_.fill(0);
  regionPeakN_.fill(0);
  regionExceeded_.fill(false);
  forceSampleAvailable_ = false;
  externalTorqueFeedback_ = false;
  highPassCompensation_ = false;
  externalJointTorqueNormNm_ = 0;
  contactSelection_ = {};
  selectedPointForceValid_ = false;
  selectedForceRegion_ = -1;
  selectedTorqueForceN_ = selectedMujocoForceN_ = selectedForceDifferenceN_ = selectedContactPointDistanceM_
      = std::numeric_limits<double>::quiet_NaN();
  publishContactSelection();
#endif
}

#ifdef WITH_SMPLH_CONTACT_LOGGING
void KinovaPositionSSMPFLController::publishContactSelection()
{
  auto & store = datastore();
  if(!store.has(smplh_contact::selectionDatastoreKey))
    store.make<smplh_contact::Selection>(smplh_contact::selectionDatastoreKey);
  store.assign<smplh_contact::Selection>(smplh_contact::selectionDatastoreKey, contactSelection_);
}

void KinovaPositionSSMPFLController::updateContactForces()
{
  regionNormalN_.fill(0);
  regionPeakN_.fill(0);
  selectedPointForceValid_ = false;
  selectedForceRegion_ = -1;
  selectedTorqueForceN_ = selectedMujocoForceN_ = selectedForceDifferenceN_ = selectedContactPointDistanceM_
      = std::numeric_limits<double>::quiet_NaN();
  forceSampleAvailable_ = false;
  if(datastore().has(smplh_contact::datastoreKey))
  {
    const auto & forces = datastore().get<smplh_contact::Snapshot>(smplh_contact::datastoreKey);
    forceSampleAvailable_ = forces.valid;
    if(forceSampleAvailable_)
    {
      regionNormalN_ = forces.positiveNormalSumN;
      regionPeakN_ = forces.peakPositiveNormalSumN;
      selectedPointForceValid_ = forces.selectedPointValid && forces.selectedRegion < regionLimitN_.size();
      selectedForceRegion_ = selectedPointForceValid_ ? static_cast<int>(forces.selectedRegion) : -1;
      if(selectedPointForceValid_)
      {
        selectedTorqueForceN_ = forces.selectedTorqueForceN;
        selectedMujocoForceN_ = forces.selectedMujocoForceN;
        selectedForceDifferenceN_ = forces.selectedForceDifferenceN;
        selectedContactPointDistanceM_ = forces.selectedContactPointDistanceM;
      }
    }
    externalTorqueFeedback_ = forces.externalTorqueFeedback;
    highPassCompensation_ = forces.highPassCompensation;
    externalJointTorqueNormNm_ = forces.externalJointTorqueNormNm;
  }
  for(size_t i = 0; i < regionNormalN_.size(); ++i)
    regionExceeded_[i] = forceSampleAvailable_ && regionNormalN_[i] > regionLimitN_[i];
}
#endif

void KinovaPositionSSMPFLController::configureConvexDistances(const std::string & humanName,
                                                                const mc_rtc::Configuration & safety)
{
  auto & human = robots().robot(humanName);
  if(safety.has("HumanAdditionalConvexes"))
  {
    const auto additional = safety("HumanAdditionalConvexes");
    for(const auto & name : additional.keys())
    {
      if(human.convexes().count(name))
        mc_rtc::log::error_and_throw("Additional human collision hull already exists: {}", name);
      const auto hull = additional(name);
      auto shape = std::make_shared<sch::S_Polyhedron>();
      shape->constructFromFile(hull("File"));
      if(shape->getTrianglesNumber() < 4)
        mc_rtc::log::error_and_throw("Invalid human collision hull {}", name);
      human.addConvex(name, hull("Body"), std::move(shape));
    }
  }
  safetyConstraint_->configureConvexPairs(human,
      safety("HumanConvexes", std::map<std::string, std::vector<std::string>>{}));
  trackingStatusKey_ = safety("TrackingStatusKey", "SMPLHTracking::" + humanName);
  humanName_ = humanName;
  convexSnapshot_.regions.reserve(safetyConstraint_->pairs().size());
  logger().addLogEntry("SSMPFL_convex_query_seconds", [this]() { return convexQuerySeconds_; });
}

KinovaPositionSSMPFLController::ConvexMeasurement KinovaPositionSSMPFLController::measureConvexDistances()
{
  const auto start = std::chrono::steady_clock::now();
  convexSnapshot_.error.clear();
  convexSnapshot_.regions.clear();
  convexQuerySeconds_ = 0.;
  if(humanName_.empty()) { return ConvexMeasurement::NoHuman; }
  const auto & key = trackingStatusKey_;
  if(!datastore().has(key))
  {
    convexSnapshot_.error = "tracking status unavailable";
    return ConvexMeasurement::Unavailable;
  }
  const auto & tracking = datastore().get<mc_rtc::Configuration>(key);
  const double age = tracking("age", -1.);
  if(tracking("requiresFresh", false) && (!tracking("acquired", false) || !tracking("fresh", false)))
  {
    convexSnapshot_.error = "live human tracking not fresh";
    return ConvexMeasurement::Unavailable;
  }
  if(!tracking("acquired", false)) { return ConvexMeasurement::NoHuman; }
  if(!std::isfinite(age) || age < 0.)
  {
    convexSnapshot_.error = "invalid human pose age";
    return ConvexMeasurement::Unavailable;
  }
  if(age > maxSampleAge_)
  {
    if(!tracking("requiresFresh", false)) { return ConvexMeasurement::NoHuman; }
    convexSnapshot_.error = "live human tracking expired";
    return ConvexMeasurement::Unavailable;
  }
  const bool useHumanVelocity = tracking("fresh", false) && tracking("velocityValid", false);
  const auto array = [](const Eigen::Vector3d & v) -> std::array<double, 3> { return {v.x(), v.y(), v.z()}; };
  try
  {
    for(const auto & result : safetyConstraint_->measureConvexPairs(useHumanVelocity))
    {
      const auto & measurement = result.measurement;
      auto & sample = convexSnapshot_.regions.emplace_back();
      sample.region = measurement.region;
      sample.link = measurement.link;
      sample.distance = measurement.distance;
      sample.robot_body = measurement.robotBody;
      sample.human_point = array(measurement.humanPointWorld);
      sample.robot_point = array(measurement.robotPointWorld);
      sample.direction = array(-measurement.normal);
      sample.robot_point_body_local = array(measurement.robotPointBodyLocal);
      sample.human_velocity = array(measurement.humanVelocity);
      sample.robot_velocity = array(result.robotVelocity);
      sample.human_velocity_valid = measurement.humanVelocity.allFinite();
      sample.robot_velocity_valid = result.robotVelocity.allFinite();
      sample.closest_points_valid = measurement.witnessesValid;
      sample.direction_valid = measurement.normal.allFinite();
    }
  }
  catch(const std::exception & e)
  {
    convexSnapshot_.error = e.what();
    return ConvexMeasurement::Unavailable;
  }
  convexSnapshot_.sample_simulation_time = time_ - age;
  convexQuerySeconds_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  return ConvexMeasurement::Ready;
}

void KinovaPositionSSMPFLController::holdCommand()
{
  // The cyclic interface holds q, so the commanded derivatives must also
  // reflect a stationary reference before the next QP starts.
  auto & command = robot();
  for(auto & velocity : command.alpha()) { std::fill(velocity.begin(), velocity.end(), 0.); }
  for(auto & acceleration : command.alphaD()) { std::fill(acceleration.begin(), acceleration.end(), 0.); }
  command.forwardVelocity();
  command.forwardAcceleration();
}

void KinovaPositionSSMPFLController::pauseMotion(const std::string & reason)
{
  if(!fallback_ || fallbackReason_ != reason) mc_rtc::log::warning("SSM+PFL pausing command: {}", reason);
  fallback_ = true;
  fallbackReason_ = reason;
  activePairs_ = 0;
  limitingPair_ = "none";
  limitingSpeed_ = 0;
  speedPlot_ = SpeedPlotSample{};
  selectedObserverForceN_ = std::numeric_limits<double>::quiet_NaN();
#ifdef WITH_SMPLH_CONTACT_LOGGING
  contactSelection_ = {};
  publishContactSelection();
#endif
  // No QP is run for this tick, so the last robot position command is retained.
  // Keep the GUI target for automatic recovery when measurements return.
  holdCommand();
  safetyConstraint_->clear();
}

#ifdef WITH_SMPLH_CONTACT_LOGGING
KinovaPositionSSMPFLController::ConvexMeasurement
KinovaPositionSSMPFLController::fixtureDistances() {
  auto &x = impact_;
  convexSnapshot_.error = "Invalid or missing CBSF simulation snapshot";
  if (!forceSampleAvailable_)
    return ConvexMeasurement::Unavailable;
  const auto &snap =
      datastore().get<smplh_contact::Snapshot>(smplh_contact::datastoreKey);
  const auto &f = snap.fixture;
  if (!f.enabled || snap.time <= x.stamp ||
      f.region >= smplh_contact::regions.size() ||
      x.region != smplh_contact::regions[f.region] ||
      !safetyConstraint_->regions().count(x.region))
    return ConvexMeasurement::Unavailable;
  x.stamp = snap.time;
  x.fixture.enabled = f.enabled;
  x.fixture.unexpected = f.unexpected;
  x.fixture.contacts = f.contacts;
  x.fixture.displacement = f.displacement;
  x.fixture.travel = f.travel;
  x.fixture.spring = f.spring;
  x.fixture.damping = f.damping;
  x.fixture.face = f.face;
  x.fixture.axis = f.axis;
  convexSnapshot_.regions.clear();
  bool found = false;
  for (size_t i = 0; i < links.size(); ++i) {
    const auto &w = f.witnesses[i];
    auto &r = convexSnapshot_.regions.emplace_back();
    r.region = x.region;
    r.link = links[i];
    r.robot_body = w.body;
    if (r.link == x.link && w.body == x.body)
      found = true;
    r.robot_velocity = w.velocity;
    r.robot_velocity_valid = true;
    r.distance = w.distance;
    r.robot_point = w.robot;
    r.robot_point_body_local = w.local;
    r.human_point = w.plate;
    for (int k = 0; k < 3; ++k) {
      r.direction[k] = -w.normal[k];
      r.human_velocity[k] = f.velocity * f.axis[k];
    }
    r.closest_points_valid = r.direction_valid = r.human_velocity_valid = true;
  }
  convexSnapshot_.sample_simulation_time = time_;
  return found ? ConvexMeasurement::Ready : ConvexMeasurement::Unavailable;
}
#endif

#ifdef WITH_BOTA_HARDWARE
void KinovaPositionSSMPFLController::configureHardwareImpact(const mc_rtc::Configuration & config)
{
  auto & h = hardware_;
  auto & x = impact_;
  const Eigen::Vector3d face = config("FixtureFace");
  const Eigen::Vector3d axis = config("FixtureAxis");
  h.face = face;
  h.axis = axis;
  h.radius = config("FixtureRadius");
  h.thickness = config("FixtureThickness");
  h.travel = config("MaxTravel");
  h.contactN = config("ContactForceN");
  h.releaseN = config("ReleaseForceN");
  h.maximumN = config("MaxForceN");
  h.orientationTolerance = config("OrientationToleranceRad");
  h.lateralTolerance = config("LateralToleranceM");
  h.forceSign = config("ForceSign", 1.0);
  h.sensor = config("ForceSensor", std::string("BotaForceSensor"));
  const auto positive = [](double v) { return std::isfinite(v) && v > 0; };
  if(!h.face.allFinite() || !h.axis.allFinite() || !positive(h.axis.norm())
     || !positive(h.radius) || !positive(h.thickness) || !positive(h.travel)
     || !positive(h.contactN) || !positive(h.maximumN) || h.maximumN <= h.contactN
     || !std::isfinite(h.releaseN) || h.releaseN < 0 || h.releaseN >= h.contactN
     || !positive(h.orientationTolerance) || h.orientationTolerance >= 0.5
     || !positive(h.lateralTolerance) || h.lateralTolerance >= h.radius
     || (h.forceSign != 1.0 && h.forceSign != -1.0) || x.penetration >= h.travel
     || !robot().hasForceSensor(h.sensor) || robot().forceSensor(h.sensor).parentBody() != x.body
     || x.link != "joint_7" || !safetyConstraint_->regions().count(x.region))
    mc_rtc::log::error_and_throw("Invalid Bota impact configuration or incompatible robot module");
  h.axis.normalize();
  const double orientationStiffness = config("OrientationStiffness", 5.0);
  const double orientationWeight = config("OrientationWeight", 100.0);
  if(!positive(orientationStiffness) || !positive(orientationWeight))
    mc_rtc::log::error_and_throw("Invalid Bota orientation task gains");
  h.orientationTask = std::make_shared<mc_tasks::OrientationTask>(robot().frame("ImpactPoint"),
      orientationStiffness, orientationWeight);
  solver().addTask(h.orientationTask);

  // A rigid, registered cylinder represents the unloaded CBSF measuring plate.
  // The Bota wrench and measured flange position provide the contact and travel signals.
  auto & ground = robots().robot("ground");
  const auto & body = ground.mb().body(0).name();
  const auto & pose = ground.bodyPosW(body);
  const Eigen::Vector3d a = pose.rotation() * (h.face - pose.translation());
  const Eigen::Vector3d b = pose.rotation() * (h.face + h.thickness * h.axis - pose.translation());
  ground.addConvex("CBSF_plate", body, std::make_shared<sch::S_Cylinder>(
      sch::Point3(a.x(), a.y(), a.z()), sch::Point3(b.x(), b.y(), b.z()), h.radius));
  safetyConstraint_->configureConvexPairs(ground, {{x.region, {"CBSF_plate"}}});
  gui()->addElement({"SensorImpact"},
      mc_rtc::gui::Label("Bota ready", [this]() { return hardware_.ready ? "Ready" : "Waiting for valid unloaded data"; }),
      mc_rtc::gui::Label("Normal force (N)", [this]() { return hardware_.normalForce; }),
      mc_rtc::gui::Label("Bota sample age (s)", [this]() { return hardware_.sampleAge; }));
  logger().addLogEntry("Impact_bota_normal_N", [this]() { return hardware_.normalForce; });
  logger().addLogEntry("Impact_bota_sample_age_s", [this]() { return hardware_.sampleAge; });
  logger().addLogEntry("Impact_bota_timestamp", [this]() { return static_cast<double>(hardware_.timestamp); });
  logger().addLogEntry("Impact_bota_ready", [this]() { return hardware_.ready; });
  logger().addLogEntry("Impact_bota_wrench", [this]() {
    return realRobot().forceSensor(hardware_.sensor).wrench();
  });
}

Eigen::Vector3d KinovaPositionSSMPFLController::measuredImpactPoint() const
{
  const auto & pose = realRobot().bodyPosW(impact_.body);
  return pose.translation() + pose.rotation().transpose() * impact_.offset;
}

bool KinovaPositionSSMPFLController::hardwareAligned() const
{
  const Eigen::Vector3d normal = realRobot().bodyPosW(impact_.body).rotation().transpose().col(2);
  return normal.allFinite() && normal.dot(hardware_.axis) >= std::cos(hardware_.orientationTolerance);
}

KinovaPositionSSMPFLController::ConvexMeasurement KinovaPositionSSMPFLController::hardwareFixtureDistances()
{
  auto & h = hardware_;
  auto & x = impact_;
  auto & f = x.fixture;
  h.ready = false;
  f.enabled = false;
  h.sampleAge = std::numeric_limits<double>::infinity();
  h.normalForce = std::numeric_limits<double>::quiet_NaN();
  convexSnapshot_.error = "Missing, stale or invalid Bota sample";
  if(!datastore().has(BotaSample::key)) { h.readyTime = 0; return ConvexMeasurement::Unavailable; }
  const auto & status = datastore().get<BotaSample>(BotaSample::key);
  h.sampleAge = status.age;
  h.newSample = h.timestamp != status.timestamp;
  h.timestamp = status.timestamp;
  if(!status.valid) { h.readyTime = 0; return ConvexMeasurement::Unavailable; }
  const auto & measured = realRobot();
  const auto & sensor = measured.forceSensor(h.sensor);
  const Eigen::Vector3d forceWorld = sensor.worldWrenchWithoutGravity(measured).force();
  h.normalForce = -h.forceSign * h.axis.dot(forceWorld);
  const Eigen::Vector3d point = measuredImpactPoint();
  if(!forceWorld.allFinite() || !point.allFinite() || !std::isfinite(h.normalForce))
  {
    h.readyTime = 0;
    return ConvexMeasurement::Unavailable;
  }
  const double travel = h.axis.dot(point - h.face);
  const double lateral = (point - h.face - travel * h.axis).norm();
  h.contact = h.contact ? h.normalForce > h.releaseN : h.normalForce >= h.contactN;
  f.contacts = h.contact ? 1 : 0;
  f.displacement = std::max(0., travel);
  f.travel = h.travel;
  f.spring = f.damping = std::numeric_limits<double>::quiet_NaN();
  f.unexpected = forceWorld.norm() > h.maximumN || (h.contact && travel < -x.positionTolerance)
      || (!h.contact && forceWorld.norm() >= h.contactN);
  if(x.state == "Approach" || x.state == "Retract")
    f.unexpected = f.unexpected || lateral > h.lateralTolerance || !hardwareAligned();
  for(int k = 0; k < 3; ++k) { f.face[k] = h.face[k]; f.axis[k] = h.axis[k]; }
  convexSnapshot_.regions.clear();
  try
  {
    const auto array = [](const Eigen::Vector3d & v) -> std::array<double, 3> { return {v.x(), v.y(), v.z()}; };
    for(const auto & result : safetyConstraint_->measureConvexPairs(false))
    {
      const auto & m = result.measurement;
      auto & sample = convexSnapshot_.regions.emplace_back();
      sample.region = m.region;
      sample.link = m.link;
      sample.distance = m.distance;
      sample.robot_body = m.robotBody;
      sample.human_point = array(m.humanPointWorld);
      sample.robot_point = array(m.robotPointWorld);
      sample.robot_point_body_local = array(m.robotPointBodyLocal);
      sample.direction = array(-m.normal);
      sample.robot_velocity = array(result.robotVelocity);
      if(m.link == x.link && (x.state == "Approach" || x.state == "Retract"))
      {
        // The impact row uses the centre of the sensing flange, with the
        // approach direction of the registered plate. Keep the closest
        // wrist/tool clearance as a conservative distance bound.
        const Eigen::Vector3d modelPoint = robot().frame("ImpactPoint").position().translation();
        const double gap = h.axis.dot(h.face - modelPoint);
        sample.distance = std::min(m.distance, std::max(0., gap));
        if(m.distance <= 1e-6 && gap > x.positionTolerance) { f.unexpected = true; }
        sample.robot_body = x.body;
        sample.robot_point = array(modelPoint);
        sample.robot_point_body_local = array(x.offset);
        sample.human_point = array(modelPoint + gap * h.axis);
        sample.direction = array(-h.axis);
        rbd::Jacobian jac(measured.mb(), x.body, x.offset);
        sample.robot_velocity = array(jac.velocity(measured.mb(), measured.mbc()).linear());
      }
      else if(m.distance <= 1e-6) { f.unexpected = true; }
      sample.human_velocity = {0., 0., 0.};
      sample.robot_velocity_valid = true;
      sample.human_velocity_valid = sample.closest_points_valid = sample.direction_valid = true;
    }
  }
  catch(const std::exception & e)
  {
    convexSnapshot_.error = e.what();
    h.readyTime = 0;
    return ConvexMeasurement::Unavailable;
  }
  h.readyTime = !h.contact && !f.unexpected && f.displacement < f.travel ? h.readyTime + solver().dt() : 0.;
  h.ready = h.readyTime >= 0.1;
  f.enabled = true;
  x.stamp = time_;
  convexSnapshot_.sample_simulation_time = time_;
  convexSnapshot_.error.clear();
  return ConvexMeasurement::Ready;
}
#endif

#ifdef WITH_SENSOR_IMPACT
KinovaPositionSSMPFLController::ConvexMeasurement KinovaPositionSSMPFLController::impactDistances()
{
#ifdef WITH_BOTA_HARDWARE
  if(hardwareImpact_) { return hardwareFixtureDistances(); }
#endif
#ifdef WITH_SMPLH_CONTACT_LOGGING
  return fixtureDistances();
#else
  return ConvexMeasurement::Unavailable;
#endif
}
#endif

bool KinovaPositionSSMPFLController::updateSafetyRows()
{
#ifdef WITH_SMPLH_CONTACT_LOGGING
  contactSelection_ = {};
#endif
  activePairs_ = 0;
  limitingPair_ = "none";
  limitingSpeed_ = 0;
  speedPlot_ = SpeedPlotSample{};
#ifdef WITH_SMPLH_CONTACT_LOGGING
  selectedObserverForceN_ = std::numeric_limits<double>::quiet_NaN();
#endif
  const auto measurement =
#ifdef WITH_SENSOR_IMPACT
      impactMode_ ? impactDistances() :
#endif
                  measureConvexDistances();
  if(measurement == ConvexMeasurement::NoHuman)
  {
    safetyConstraint_->clear();
    fallback_ = false;
    fallbackReason_.clear();
    sampleAge_ = std::numeric_limits<double>::quiet_NaN();
#ifdef WITH_SMPLH_CONTACT_LOGGING
    publishContactSelection();
#endif
    return true;
  }
  if(measurement == ConvexMeasurement::Unavailable)
  {
    pauseMotion(convexSnapshot_.error);
    return false;
  }
  const auto * snapshot = &convexSnapshot_;
  sampleAge_ = time_ - snapshot->sample_simulation_time;
  if(!std::isfinite(sampleAge_) || sampleAge_ < -solver().dt() || sampleAge_ > maxSampleAge_)
  { pauseMotion("distance sample stale or timestamp invalid"); return false; }
  if(snapshot->regions.size() != safetyConstraint_->pairs().size())
  { pauseMotion("missing monitored region/link pairs"); return false; }
  std::map<std::pair<std::string, std::string>, const human_robot_distance::RegionDistance *> samples;
  for(const auto & sample : snapshot->regions)
    if(!samples.emplace(std::make_pair(sample.region, sample.link), &sample).second)
    { pauseMotion("duplicate region/link pair"); return false; }

  std::vector<mc_solver::SSMPFLConstraint::Measurement> measurements;
  measurements.reserve(safetyConstraint_->pairs().size());
  double closestDistance = std::numeric_limits<double>::infinity();
  size_t closestIndex = 0;
  for(size_t i = 0; i < safetyConstraint_->pairs().size(); ++i)
  {
    const auto & [region, link] = safetyConstraint_->pairs()[i];
    const std::string label = region + "/" + link;
    const auto found = samples.find({region, link});
    if(found == samples.end()) { pauseMotion("missing pair " + label); return false; }
    const auto & sample = *found->second;
    if(!std::isfinite(sample.distance) || sample.distance < 0
       || !sample.closest_points_valid || !sample.direction_valid || sample.robot_body.empty())
    { pauseMotion("invalid distance or witness at " + label); return false; }
    if(!sample.human_velocity_valid)
    { pauseMotion("human velocity unavailable at " + label); return false; }
    Eigen::Vector3d normal(-sample.direction[0], -sample.direction[1], -sample.direction[2]);
    const double length = normal.norm();
    if(!normal.allFinite() || !std::isfinite(length) || length < 1e-9)
    { pauseMotion("invalid normal at " + label); return false; }
    normal /= length;
    const Eigen::Vector3d local(sample.robot_point_body_local[0], sample.robot_point_body_local[1],
                                sample.robot_point_body_local[2]);
    if(!local.allFinite()) { pauseMotion("invalid local witness at " + label); return false; }
    try { robot().bodyIndexByName(sample.robot_body); }
    catch(const std::exception &) { pauseMotion("unknown robot body at " + label); return false; }
    const auto & bodyPose = robot().bodyPosW(sample.robot_body);
    const Eigen::Vector3d modelWitness = bodyPose.rotation().transpose() * local + bodyPose.translation();
    const Eigen::Vector3d sampledWitness(sample.robot_point[0], sample.robot_point[1], sample.robot_point[2]);
    if(!sampledWitness.allFinite() || !std::isfinite((modelWitness - sampledWitness).norm())
       || (modelWitness - sampledWitness).norm() > maxModelWitnessError_)
    { pauseMotion("robot model/witness disagreement at " + label); return false; }
    const Eigen::Vector3d humanVelocity(sample.human_velocity[0], sample.human_velocity[1],
                                        sample.human_velocity[2]);
    if(!humanVelocity.allFinite()) { pauseMotion("invalid human velocity at " + label); return false; }
    mc_solver::SSMPFLConstraint::Measurement measurement;
    measurement.region = region;
    measurement.link = link;
    measurement.robotBody = sample.robot_body;
    measurement.robotPointBodyLocal = local;
    measurement.normal = normal;
    measurement.humanVelocity = humanVelocity;
    measurement.distance = sample.distance;
    measurement.robotPointWorld = sampledWitness;
    measurement.humanPointWorld = Eigen::Vector3d(sample.human_point[0], sample.human_point[1], sample.human_point[2]);
    if(!measurement.humanPointWorld.allFinite())
    { pauseMotion("invalid human witness at " + label); return false; }
    measurement.witnessesValid = true;
    measurements.push_back(std::move(measurement));
    if(sample.distance < closestDistance) { closestDistance = sample.distance; closestIndex = i; }
  }
  try { safetyConstraint_->setMeasurements(measurements); }
  catch(const std::exception & e) { pauseMotion(std::string("invalid SSM+PFL row: ") + e.what()); return false; }
  const auto & rowData = safetyConstraint_->rowData();
  double smallestMargin = std::numeric_limits<double>::infinity();
  for(size_t i = 0; i < rowData.size(); ++i)
  {
    const auto & row = rowData[i];
    const auto & [region, link] = safetyConstraint_->pairs()[i];
    const std::string label = region + "/" + link;
    const double margin = row.robotSpeedBudget - row.robotApproach;
    if(margin < smallestMargin) { smallestMargin = margin; limitingPair_ = label; limitingSpeed_ = row.robotSpeedBudget; }
  }
  activePairs_ = static_cast<int>(rowData.size());
  size_t selected = closestIndex;
#ifdef WITH_SENSOR_IMPACT
  if (impactMode_) {
    for (size_t i = 0; i < measurements.size(); ++i)
      if (measurements[i].link == impact_.link)
        selected = i;
    const auto &p = safetyConstraint_->regions().at(impact_.region);
    const auto &m = measurements[selected];
    impact_.velocity = m.normal.dot(Eigen::Map<const Eigen::Vector3d>(
        samples.at(safetyConstraint_->pairs()[selected])
            ->robot_velocity.data()));
#ifdef WITH_BOTA_HARDWARE
    if(hardwareImpact_)
    {
      const auto & measured = realRobot();
      rbd::Jacobian jac(measured.mb(), impact_.body, impact_.offset);
      impact_.velocity = hardware_.axis.dot(jac.velocity(measured.mb(), measured.mbc()).linear());
    }
#endif
    impact_.selectedRow = selected;
    impact_.limit = rowData[selected].robotSpeedBudget;
    double pfl =
        rowData[selected].robotSpeedBudget - m.normal.dot(m.humanVelocity);
    impact_.mass = m.distance <= p.distanceMarginM && pfl > 0
                       ? std::pow(p.forceMaxN / pfl, 2) / p.stiffnessNPerM
                       : NAN;
  }
#endif
  const auto & closestPair = safetyConstraint_->pairs()[closestIndex];
  const auto & closest = *samples.at(closestPair);
  const auto & closestRow = rowData[closestIndex];
  if(datastore().has("EF_Estimator::externalTorques"))
  {
    const Eigen::VectorXd estimated = datastore().call<Eigen::VectorXd>("EF_Estimator::externalTorques");
    const auto &approachJacobian = rowData[selected].directionalJacobian;
    const double norm2 = approachJacobian.squaredNorm();
    if(estimated.size() == approachJacobian.size() && estimated.allFinite() && norm2 > 1e-12 && std::isfinite(norm2))
    {
      // External contact force acts opposite to the direction of robot approach.
      const double force = -approachJacobian.dot(estimated) / norm2;
      if(std::isfinite(force)) selectedObserverForceN_ = std::max(0.0, force);
    }
  }
  speedPlot_.pair = closestPair.first + "/" + closestPair.second;
  speedPlot_.distance = closest.distance;
  speedPlot_.current = closestRow.robotApproach;
  speedPlot_.limit = closestRow.robotSpeedBudget;
  speedPlot_.humanApproach = measurements[closestIndex].normal.dot(measurements[closestIndex].humanVelocity);
  speedPlot_.drift = closestRow.jacobianDrift;
  speedPlot_.directional = closestRow.directionalJacobian;
  speedPlot_.sampled = std::numeric_limits<double>::quiet_NaN();
  if(closest.robot_velocity_valid)
  {
    const Eigen::Vector3d sampledVelocity(closest.robot_velocity[0], closest.robot_velocity[1],
                                          closest.robot_velocity[2]);
    if(sampledVelocity.allFinite()) speedPlot_.sampled = measurements[closestIndex].normal.dot(sampledVelocity);
  }
#ifdef WITH_SMPLH_CONTACT_LOGGING
  const auto &pair = safetyConstraint_->pairs()[selected];
  const auto &witness = *samples.at(pair);
  const std::string closestRegion(pair.first);
  const auto regionIt = std::find(smplh_contact::regions.begin(), smplh_contact::regions.end(), closestRegion);
  if(regionIt != smplh_contact::regions.end())
  {
    contactSelection_.valid = true;
    contactSelection_.time = time_;
    contactSelection_.region = static_cast<size_t>(std::distance(smplh_contact::regions.begin(), regionIt));
    contactSelection_.robotBody = witness.robot_body;
    for(int k = 0; k < 3; ++k)
    {
      contactSelection_.position[k] = witness.robot_point[k];
      contactSelection_.normal[k] = measurements[selected].normal[k];
    }
  }
  publishContactSelection();
#endif
  fallback_ = false;
  fallbackReason_.clear();
  speedPlot_.valid = true;
  return true;
}

bool KinovaPositionSSMPFLController::run()
{
#ifdef WITH_SENSOR_IMPACT
  impact_.binding = false;
#endif
#ifdef WITH_SMPLH_CONTACT_LOGGING
  updateContactForces();
#endif
  // Keep running the FSM lifecycle and accepting GUI targets during a pause.
  // The robot command changes only after a QP with current safety rows succeeds.
  mc_control::fsm::Controller::run(mc_solver::FeedbackType::SkipQP);
  time_ += solver().dt();
  const bool canSolve = updateSafetyRows();
  updateContacts();
#ifdef WITH_SENSOR_IMPACT
  if (impactMode_) {
    auto &x = impact_;
    if (!canSolve && (x.state != "Rest" || x.stamp >= 0))
      x.fault();
    if (canSolve && x.state != "Fault") {
      double error = 0;
      for (size_t i = 0; i < rest_.size(); ++i)
        if (!rest_[i].empty())
          error = std::max(error, std::abs(rest_[i][0] - robot().q()[i][0]));
      for (size_t i = 0; i < rest_.size(); ++i)
        if (!rest_[i].empty())
          error = std::max(error, std::abs(rest_[i][0] - realRobot().q()[i][0]));
      if (!hardwareImpact_ && x.state == "Rest" && !x.trial && x.stamp > .5 &&
          std::getenv("CBSF_AUTO_START") &&
          std::string(std::getenv("CBSF_AUTO_START")) == "1") {
        ++x.trial;
        x.enter("PreImpact");
      }
      Eigen::Vector3d point = robot().frame("ImpactPoint").position().translation();
      bool aligned = true;
      bool freshContactSample = true;
#ifdef WITH_BOTA_HARDWARE
      if(hardwareImpact_)
      {
        point = measuredImpactPoint();
        aligned = hardwareAligned();
        freshContactSample = hardware_.newSample;
        const bool retracting = x.state == "Retract" || x.state == "Approach";
        if(retracting && !aligned) { x.fault(); }
      }
#endif
      if(x.state != "Fault") { x.advance(solver().dt(), point, error, aligned, freshContactSample); }
      positionTask_->position(x.target);
#ifdef WITH_BOTA_HARDWARE
      if(hardwareImpact_)
      {
        const bool returning = x.state == "Rest" || x.state == "Complete" || x.state == "Return";
        hardware_.orientationTask->orientation(returning ? hardware_.homeOrientation : hardware_.impactOrientation);
      }
#endif
    }
    if (x.state == "Fault")
    {
      holdCommand();
      return !hardwareImpact_;
    }
    if(hardwareImpact_ && (x.state == "Rest" || x.state == "Complete"))
    {
      holdCommand();
      return true;
    }
  }
#endif
  if(!canSolve) { solverSuccess_ = false; return true; }
  if(awaitingPositionTarget_)
  {
    if((positionTask_->position() - initialPosition_).norm() <= 1e-9) { return true; }
    awaitingPositionTarget_ = false;
  }
  const auto previousCommand = robot().mbc();
  // The human is an externally measured state. TVM integrates all articulated
  // robots, including the human, using their velocities after a successful QP.
  // Preserve the tracking sample (including its measured velocity) so that
  // both the next distance query and MuJoCo see the last received pose.
  auto * human = humanName_.empty() ? nullptr : &robots().robot(humanName_);
  std::optional<rbd::MultiBodyConfig> humanSample;
  if(human) { humanSample = human->mbc(); }
  solverSuccess_ = solver().run(mc_solver::FeedbackType::None);
  if(human) { human->mbc() = std::move(*humanSample); }
  if(!solverSuccess_)
  {
    robot().mbc() = previousCommand;
    holdCommand();
    if(!fallback_ || fallbackReason_ != "QP solve failed") mc_rtc::log::warning("SSM+PFL QP solve failed; retrying next tick");
    fallback_ = true;
    fallbackReason_ = "QP solve failed";
#ifdef WITH_SENSOR_IMPACT
    if (impactMode_)
      impact_.fault();
#endif
    speedPlot_.predicted = std::numeric_limits<double>::quiet_NaN();
    return !hardwareImpact_;
  }
  // The cyclic position interface sends q directly. Check its actual step in
  // addition to the QP's velocity constraint, including when a damper would
  // otherwise demand a faster correction.
  for(const auto & name : robot().refJointOrder())
  {
    const auto j = robot().jointIndexByName(name);
    const double step = robot().q()[j][0] - previousCommand.q[j][0];
    const double minStep = robot().vl()[j][0] * jointVelocityPercent_ * solver().dt();
    const double maxStep = robot().vu()[j][0] * jointVelocityPercent_ * solver().dt();
    constexpr double tolerance = 1e-9;
    if(!std::isfinite(step) || step < minStep - tolerance || step > maxStep + tolerance)
    {
      robot().mbc() = previousCommand;
      solverSuccess_ = false;
      pauseMotion("joint velocity limit exceeded by " + name);
      mc_rtc::log::error("Kinova position command rejected: {} step {:.6g} rad outside [{:.6g}, {:.6g}] rad", name, step, minStep, maxStep);
      return false;
    }
  }
  if(speedPlot_.valid)
  {
    // Predict the plotted point's next approach speed from the QP acceleration.
    const Eigen::VectorXd acceleration = rbd::dofToVector(robot().mb(), robot().alphaD());
#ifdef WITH_SENSOR_IMPACT
    if (impactMode_) {
      const auto &row = safetyConstraint_->rowData().at(impact_.selectedRow);
      const double slack = row.accelerationBound - solver().dt() * row.directionalJacobian.dot(acceleration);
      impact_.binding = std::abs(slack) <= 1e-6;
    }
#endif
    speedPlot_.predicted = speedPlot_.current + solver().dt()
        * (speedPlot_.directional.dot(acceleration) + speedPlot_.drift);
  }
  return true;
}

