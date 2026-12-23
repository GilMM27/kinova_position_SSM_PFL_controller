#include "KinovaPositionSSMPFLController.h"

#include <chrono>
#include <mc_rtc/gui/Button.h>
#include <mc_rtc/gui/Robot.h>
#include <mc_rtc/gui/NumberInput.h>
#ifdef WITH_SMPLH_CONTACT_LOGGING
#  include <mc_mujoco/SmplhContactForces.h>
#endif

#include <mc_rbdyn/RobotLoader.h>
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
  mc_rtc::Configuration managed = config;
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
#ifdef WITH_SMPLH_CONTACT_LOGGING
  if (impactMode_) {
    auto cfg = config("SensorImpact");
    auto &x = impact_;
    x.region = cfg("Region", std::string("right_hand"));
    x.body = cfg("Body", std::string("bracelet_link"));
    x.link = cfg("Link", std::string("joint_7"));
    x.offset = cfg("Point", Eigen::Vector3d(0, 0, -.061525));
    if (cfg.has("Speed") || cfg.has("Overrun"))
      throw std::runtime_error("Replace SensorImpact Speed and Overrun with TargetPenetration in metres");
    cfg("Clearance", x.clearance);
    cfg("TargetPenetration", x.penetration);
    cfg("PositionTolerance", x.positionTolerance);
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
            if (impact_.state == "Rest" && std::isfinite(value) && value > 0)
              impact_.clearance = value;
          }),
        mc_rtc::gui::NumberInput("Target penetration (m)", [this]() { return impact_.penetration; },
          [this](double value) {
            if (impact_.state == "Rest" && std::isfinite(value) && value > 0)
              impact_.penetration = value;
          }),
        mc_rtc::gui::NumberInput("Position tolerance (m)", [this]() { return impact_.positionTolerance; },
          [this](double value) {
            if (impact_.state == "Rest" && std::isfinite(value) && value > 0)
              impact_.positionTolerance = value;
          }),
        mc_rtc::gui::Button("Start",
                            [this]() {
                              if (impact_.state == "Rest" &&
                                  impact_.fixture.enabled) {
                                ++impact_.trial;
                                impact_.enter("PreImpact");
                              }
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
    throw std::runtime_error("SensorImpact requires simulator contact logging");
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
  if (!safetyConstraint_ ||
      safetyConstraint_->pairs().size() !=
          (impactMode_ ? 1 : regions.size()) * links.size())
    mc_rtc::log::error_and_throw("Kinova requires one ssmPfl constraint with "
                                 "the configured region/link pairs");
  for(const auto * name : regions)
    if (!impactMode_ && !safetyConstraint_->regions().count(name))
      mc_rtc::log::error_and_throw("Missing SSM+PFL region {}", name);
  for(const auto * link : links)
    if(std::none_of(safetyConstraint_->pairs().begin(), safetyConstraint_->pairs().end(),
                    [link](const auto & pair) { return pair.second == link; }))
      mc_rtc::log::error_and_throw("Missing SSM+PFL link {}", link);
  if(!config.has("SSMPFL")) mc_rtc::log::error_and_throw("Missing SSMPFL input configuration");
  const auto safety = config("SSMPFL");
  safety("MaxSampleAgeSeconds", maxSampleAge_);
  if (!impactMode_ && safety.has("HumanRobot")) {
    configureConvexDistances(safety("HumanRobot"));
  }
  safety("MaxModelWitnessErrorM", maxModelWitnessError_);
  if(safety.has("HumanKalmanFilter"))
    humanPointSpeedBound_ = safety("HumanKalmanFilter")("HumanPointSpeedBoundMps", 2.);
  if(!std::isfinite(humanPointSpeedBound_) || humanPointSpeedBound_ <= 0.)
    mc_rtc::log::error_and_throw("HumanKalmanFilter.HumanPointSpeedBoundMps must be positive and finite");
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
#ifdef WITH_SMPLH_CONTACT_LOGGING
  if (impactMode_) {
    rest_ = robot().q();
    impact_.home = impact_.target = positionTask_->position();
    impact_.enter("Rest");
    impact_.stamp = -1;
    impact_.fixture = {};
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

void KinovaPositionSSMPFLController::configureConvexDistances(const std::string & humanName)
{
  safetyConstraint_->configureConvexPairs(robots().robot(humanName));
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
  const auto key = "SMPLHTracking::" + humanName_;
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
    const bool filtered = tracking.has("kalmanPoseError") || tracking.has("kalmanRateError");
    std::vector<double> poseError, rateError;
    std::map<int, size_t> smplJointIndices;
    const auto & human = robots().robot(humanName_);
    if(filtered)
    {
      poseError = static_cast<std::vector<double>>(tracking("kalmanPoseError"));
      rateError = static_cast<std::vector<double>>(tracking("kalmanRateError"));
      const auto valid = [](const std::vector<double> & error) {
        return error.size() == 25 && std::all_of(error.begin(), error.end(), [](double value) {
          return std::isfinite(value) && value >= 0.;
        });
      };
      if(!valid(poseError) || !valid(rateError)) throw std::runtime_error("Invalid Kalman tracking uncertainty");
      smplJointIndices.emplace(0, 0);
      for(size_t i = 1; i < 24; ++i)
        smplJointIndices.emplace(human.jointIndexByName("smplh_joint_" + std::to_string(i)), i);
    }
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
      Eigen::Vector3d humanVelocity = measurement.humanVelocity;
      if(filtered)
      {
        // Propagate local orientation/rate uncertainty to the closest human point.
        // Isotropic root translation contributes directly in world coordinates.
        const auto & body = human.convex(measurement.region).first;
        const auto local = (sva::PTransformd(measurement.humanPointWorld) * human.bodyPosW(body).inv()).translation();
        rbd::Jacobian jacobian(human.mb(), body, local);
        const auto & j = jacobian.jacobian(human.mb(), human.mbc());
        double positionMargin = poseError[24];
        double velocityMargin = rateError[24];
        int column = 0;
        for(int joint : jacobian.jointsPath())
        {
          const int dof = human.mb().joint(joint).dof();
          if(dof >= 3)
          {
            const size_t index = smplJointIndices.at(joint);
            const double lever = j.block<3, 3>(3, column).norm();
            positionMargin += lever * poseError[index];
            velocityMargin += lever * rateError[index];
          }
          column += dof;
        }
        // Include motion during the time since the camera observation.
        if(!useHumanVelocity) velocityMargin = std::max(velocityMargin, humanPointSpeedBound_);
        const double speed = std::max(humanPointSpeedBound_, humanVelocity.norm() + velocityMargin);
        sample.distance = std::max(0., sample.distance - positionMargin - age * speed);
        // The separation normal points towards the human. A negative projection
        // represents approach towards the robot.
        humanVelocity -= velocityMargin * measurement.normal;
      }
      sample.human_velocity = array(humanVelocity);
      sample.robot_velocity = array(result.robotVelocity);
      sample.human_velocity_valid = humanVelocity.allFinite();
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
  x.fixture = f;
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
#ifdef WITH_SMPLH_CONTACT_LOGGING
      impactMode_ ? fixtureDistances() :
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
#ifdef WITH_SMPLH_CONTACT_LOGGING
  if (impactMode_) {
    for (size_t i = 0; i < measurements.size(); ++i)
      if (measurements[i].link == impact_.link)
        selected = i;
    const auto &p = safetyConstraint_->regions().at(impact_.region);
    const auto &m = measurements[selected];
    impact_.velocity = m.normal.dot(Eigen::Map<const Eigen::Vector3d>(
        samples.at(safetyConstraint_->pairs()[selected])
            ->robot_velocity.data()));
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
#ifdef WITH_SMPLH_CONTACT_LOGGING
  impact_.binding = false;
  updateContactForces();
#endif
  // Keep running the FSM lifecycle and accepting GUI targets during a pause.
  // The robot command changes only after a QP with current safety rows succeeds.
  mc_control::fsm::Controller::run(mc_solver::FeedbackType::SkipQP);
  time_ += solver().dt();
  const bool canSolve = updateSafetyRows();
  updateContacts();
#ifdef WITH_SMPLH_CONTACT_LOGGING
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
      if (x.state == "Rest" && !x.trial && x.stamp > .5 &&
          std::getenv("CBSF_AUTO_START") &&
          std::string(std::getenv("CBSF_AUTO_START")) == "1") {
        ++x.trial;
        x.enter("PreImpact");
      }
      x.advance(solver().dt(),
                robot().frame("ImpactPoint").position().translation(), error);
      positionTask_->position(x.target);
    }
    if (x.state == "Fault")
      return true;
  }
#endif
  if(!canSolve) { solverSuccess_ = false; return true; }
  if(awaitingPositionTarget_)
  {
    if((positionTask_->position() - initialPosition_).norm() <= 1e-9) { return true; }
    awaitingPositionTarget_ = false;
  }
  const auto previousCommand = robot().mbc();
  solverSuccess_ = solver().run(mc_solver::FeedbackType::None);
  if(!solverSuccess_)
  {
    robot().mbc() = previousCommand;
    holdCommand();
    if(!fallback_ || fallbackReason_ != "QP solve failed") mc_rtc::log::warning("SSM+PFL QP solve failed; retrying next tick");
    fallback_ = true;
    fallbackReason_ = "QP solve failed";
#ifdef WITH_SMPLH_CONTACT_LOGGING
    if (impactMode_)
      impact_.fault();
#endif
    speedPlot_.predicted = std::numeric_limits<double>::quiet_NaN();
    return true;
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
#ifdef WITH_SMPLH_CONTACT_LOGGING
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

