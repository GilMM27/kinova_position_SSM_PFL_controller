#pragma once

#include "api.h"

#include <mc_control/mc_controller.h>
#include <mc_control/fsm/Controller.h>
#include <human_robot_distance_api/DistanceSnapshot.h>
#include <mc_tasks/PositionTask.h>
#include <mc_tasks/PostureTask.h>
#include <mc_solver/SSMPFLConstraint.h>
#ifdef WITH_SENSOR_IMPACT
#include "SensorImpact.h"
#endif
#ifdef WITH_SMPLH_CONTACT_LOGGING
#include <mc_mujoco/SmplhContactForces.h>
#endif
#ifdef WITH_BOTA_HARDWARE
#include <mc_tasks/OrientationTask.h>
#endif

#include <array>
#include <map>
#include <memory>
#include <limits>
#include <string>

/** GUI-controlled tool XYZ task with pointwise, hard SSM+PFL speed rows. */
struct KinovaPositionSSMPFLController_DLLAPI KinovaPositionSSMPFLController : public mc_control::fsm::Controller
{
  KinovaPositionSSMPFLController(mc_rbdyn::RobotModulePtr rm, double dt,
                                 const mc_rtc::Configuration & config);
  ~KinovaPositionSSMPFLController() override;

  void reset(const mc_control::ControllerResetData & data) override;
  bool run() override;

private:
  void configureConvexDistances(const std::string & humanName, const mc_rtc::Configuration & safety);
  enum class ConvexMeasurement
  {
    Ready,
    NoHuman,
    Unavailable
  };
  ConvexMeasurement measureConvexDistances();
  bool updateSafetyRows();

  bool impactMode_ = false;
  bool hardwareImpact_ = false;
#ifdef WITH_SENSOR_IMPACT
  SensorImpact impact_;
  std::vector<std::vector<double>> rest_;
  ConvexMeasurement impactDistances();
#endif
#ifdef WITH_SMPLH_CONTACT_LOGGING
  ConvexMeasurement fixtureDistances();
#endif
#ifdef WITH_BOTA_HARDWARE
  void configureHardwareImpact(const mc_rtc::Configuration & config);
  ConvexMeasurement hardwareFixtureDistances();
  Eigen::Vector3d measuredImpactPoint() const;
  bool hardwareAligned() const;
  struct HardwareImpact
  {
    Eigen::Vector3d face, axis;
    Eigen::Matrix3d homeOrientation, impactOrientation;
    std::shared_ptr<mc_tasks::OrientationTask> orientationTask;
    std::string sensor;
    double radius = 0, thickness = 0, travel = 0;
    double contactN = 0, releaseN = 0, maximumN = 0;
    double orientationTolerance = 0, lateralTolerance = 0;
    double forceSign = 1, normalForce = 0, sampleAge = 0, readyTime = 0;
    uint32_t timestamp = 0;
    bool contact = false, ready = false, newSample = false;
  } hardware_;
#endif
  std::string humanName_;
  std::string trackingStatusKey_;
  human_robot_distance::Snapshot convexSnapshot_;
  double convexQuerySeconds_ = 0.;
  void holdCommand();
  void pauseMotion(const std::string & reason);
  void addSpeedPlot();

  double jointVelocityPercent_ = 0.95;
  Eigen::Vector3d initialPosition_ = Eigen::Vector3d::Zero();
  bool awaitingPositionTarget_ = false;
  std::shared_ptr<mc_tasks::PositionTask> positionTask_;
  std::shared_ptr<mc_tasks::PostureTask> postureTask_;
  std::shared_ptr<mc_solver::SSMPFLConstraint> safetyConstraint_;
#ifdef WITH_SMPLH_CONTACT_LOGGING
  std::array<double, 14> regionNormalN_{};
  std::array<double, 14> regionPeakN_{};
  std::array<double, 14> regionLimitN_{};
  std::array<bool, 14> regionExceeded_{};
  bool forceSampleAvailable_ = false;
  bool externalTorqueFeedback_ = false;
  bool highPassCompensation_ = false;
  double externalJointTorqueNormNm_ = 0;
  smplh_contact::Selection contactSelection_;
  double selectedTorqueForceN_ = 0;
  double selectedMujocoForceN_ = 0;
  double selectedForceDifferenceN_ = 0;
  double selectedContactPointDistanceM_ = 0;
  int selectedForceRegion_ = -1;
  bool selectedPointForceValid_ = false;
  void updateContactForces();
  void publishContactSelection();
#endif
  double selectedObserverForceN_ = std::numeric_limits<double>::quiet_NaN();
  bool fallback_ = false;
  bool solverSuccess_ = true;
  double time_ = 0;
  double sampleAge_ = 0;
  double maxSampleAge_ = 0.1;
  double maxModelWitnessError_ = 0.1;
  int activePairs_ = 0;
  double limitingSpeed_ = 0;
  // The limiting pair has the smallest speed margin. The plotted pair has
  // the smallest geometric clearance; they need not be the same pair.
  std::string limitingPair_ = "none";
  std::string fallbackReason_;
  struct SpeedPlotSample
  {
    // Invalid samples plot as gaps instead of retaining an old pair's values.
    bool valid = false;
    std::string pair = "none";
    double distance = 0;
    double current = 0;
    double predicted = 0;
    double sampled = 0;
    double limit = 0;
    double humanApproach = 0;
    double drift = 0;
    Eigen::RowVectorXd directional;
  } speedPlot_;
};
