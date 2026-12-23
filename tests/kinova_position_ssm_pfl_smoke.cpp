#include <mc_rbdyn/RobotLoader.h>
#include "../src/KinovaPositionSSMPFLController.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

int main(int argc, char ** argv)
{
  if(argc != 2 && argc != 3)
    throw std::runtime_error("expected SSMPFL configuration path and optional mass formulation");
  mc_rtc::Configuration config;
  config.load(std::string(argv[1]));
  config.add("PositionTask", mc_rtc::Configuration::fromYAMLData("Weight: 5.0\nStiffness: 2.0"));
  if(std::abs(config("PositionTask")("Weight", 0.0) - 5.0) > 1e-12)
    throw std::runtime_error("example position weight is not 5");
  if(std::abs(config("PositionTask")("Stiffness", 0.0) - 2.0) > 1e-12)
    throw std::runtime_error("example position stiffness is not 2");
  config("PositionTask").remove("Weight"); // Exercise the controller default separately.
  config("PositionTask").remove("Stiffness");
  auto constraintConfig = config("constraints")[0];
  if(argc == 3) constraintConfig.add("MassFormulation", std::string(argv[2]));
  std::vector<std::string> configuredLinks = constraintConfig("Links");
  std::reverse(configuredLinks.begin(), configuredLinks.end());
  constraintConfig.add("Links", configuredLinks);
  auto module = mc_rbdyn::RobotLoader::get_robot_module("Kinova");
  KinovaPositionSSMPFLController controller(module, 0.001, config);
  if(!controller.gui()->hasElement({"SSM+PFL", "Pairs", "head"}, "joint_1"))
    throw std::runtime_error("SSM+PFL pair GUI control is missing");
  if(controller.solver().backend() != mc_solver::QPSolver::Backend::TVM)
    throw std::runtime_error("position controller did not select TVM");
  if(!controller.robots().hasRobot("ground")) throw std::runtime_error("position controller did not load ground");
  const auto & tasks = controller.solver().tasks();
  auto * task = tasks.size() == 2 ? dynamic_cast<mc_tasks::PositionTask *>(tasks.front()) : nullptr;
  auto * posture = tasks.size() == 2 ? dynamic_cast<mc_tasks::PostureTask *>(tasks.back()) : nullptr;
  if(!task || task->name() != "KinovaToolPosition") throw std::runtime_error("unexpected position task setup");
  if(!posture || posture->name() != "KinovaPreferredPosture")
    throw std::runtime_error("preferred posture task is missing");
  if(std::abs(task->weight() - 5.0) > 1e-12) throw std::runtime_error("position task default weight is not 5");
  if(std::abs(task->stiffness() - 2.0) > 1e-12) throw std::runtime_error("position task default stiffness is not 2");
  if(std::abs(posture->weight() - 0.1) > 1e-12 || std::abs(posture->stiffness() - 1.0) > 1e-12)
    throw std::runtime_error("preferred posture task default gains are incorrect");
  const auto validPosture = controller.robot().q();
  auto invalidPosture = validPosture;
  invalidPosture.at(controller.robot().jointIndexByName("joint_4")).at(0) = -2.4612;
  bool rejected = false;
  try { controller.reset({invalidPosture}); }
  catch(const std::exception &) { rejected = true; }
  if(!rejected) throw std::runtime_error("startup posture outside the joint damper range was accepted");
  controller.reset({validPosture});
  auto displacedPosture = controller.robot().q();
  displacedPosture.at(controller.robot().jointIndexByName("joint_1")).at(0) += 0.1;
  posture->posture(displacedPosture);
  controller.reset({controller.robot().q()});
  if(posture->posture() != controller.robot().q())
    throw std::runtime_error("preferred posture was not anchored at reset");
  const Eigen::Vector3d initial = controller.robot().frame("tool_frame").position().translation();
  if((task->position() - initial).norm() > 1e-10)
    throw std::runtime_error("position target was not initialized to tool position");
  if(!controller.gui()->handleRequest({"Tool goal"}, "+X (5 cm)", {})
     || (task->position() - initial - Eigen::Vector3d(0.05, 0., 0.)).norm() > 1e-10
     || !controller.gui()->handleRequest({"Tool goal"}, "-X (5 cm)", {})
     || (task->position() - initial).norm() > 1e-10)
    throw std::runtime_error("Cartesian goal jog buttons did not update the target correctly");
  const Eigen::Vector3d initialTarget = initial + Eigen::Vector3d(0.1, 0.0, 0.0);
  const auto initialQ = controller.robot().q();
  if(!controller.run() || controller.robot().q() != initialQ)
    throw std::runtime_error("startup command changed before an operator position target");
  task->position(initialTarget);
  for(int i = 0; i < 10; ++i)
  {
    if(!controller.run()) throw std::runtime_error("controller failed with no configured human");
  }
  if((task->position() - initialTarget).norm() > 1e-10 || controller.robot().q() == initialQ)
    throw std::runtime_error("controller did not follow the position target with no configured human");

  // Exercise the configured mass model on the real Kinova model with every
  // region/link row populated, independently of the live human producer.
  mc_solver::SSMPFLConstraint * safety = nullptr;
  for(auto * constraint : controller.solver().constraints())
  {
    auto * ssmPfl = dynamic_cast<mc_solver::SSMPFLConstraint *>(constraint);
    if(ssmPfl) safety = ssmPfl;
  }
  if(!safety) throw std::runtime_error("missing SSM+PFL constraint");
  std::vector<mc_solver::SSMPFLConstraint::Measurement> measurements;
  for(const auto & [region, link] : safety->pairs())
  {
    mc_solver::SSMPFLConstraint::Measurement m;
    m.region = region;
    m.link = link;
    m.robotBody = controller.robot().mb().body(controller.robot().jointIndexByName(link)).name();
    m.robotPointBodyLocal = Eigen::Vector3d(0.02, 0.01, 0.03);
    m.normal = Eigen::Vector3d(1., 2., 3.).normalized();
    m.distance = 0.08;
    measurements.push_back(m);
  }
  // A witness at the center of mass has CRB inverse mass exactly 1/m.
  auto & first = measurements.front();
  const auto & robot = controller.robot();
  const auto & pose = robot.bodyPosW(first.robotBody);
  first.robotPointBodyLocal = pose.rotation() * (robot.com() - pose.translation());
  safety->setMeasurements(measurements);
  if(safety->rowData().size() != 98 || !safety->rows().allFinite() || !safety->bounds().allFinite())
    throw std::runtime_error("invalid SSM+PFL rows for Kinova mass formulation");
  if(constraintConfig("MassFormulation", std::string("directional")) == "crb")
  {
    const auto & region = safety->regions().at(first.region);
    const double stoppingTime = constraintConfig("StoppingTimeSeconds");
    const double ssm = std::max(first.distance - region.distanceMarginM, 0.) / stoppingTime;
    const double expected = ssm + region.forceMaxN / std::sqrt(region.stiffnessNPerM * robot.mass());
    if(std::abs(safety->rowData().front().robotSpeedBudget - expected) > 1e-10)
      throw std::runtime_error("Kinova CRB budget does not match the center-of-mass effective mass");
  }
  // Optional live SMPLH fixture: check the actual convex-query and QP row path.
  if(std::getenv("SMPL_KALMAN_TEST_CACHE"))
  {
    setenv("SMPLH_CACHE", std::getenv("SMPL_KALMAN_TEST_CACHE"), 1);
    config("SSMPFL").add("HumanRobot", "human");
    auto humanConfig = config.add("robots").add("human");
    humanConfig.add("module", "SMPLH");
    humanConfig.add("passive", true);
    KinovaPositionSSMPFLController liveController(module, .001, config);
    liveController.reset({liveController.robot().q()});
    auto & human = liveController.robots().robot("human");
    human.q()[0] = {1., 0., 0., 0., 4., 0., 1.};
    human.forwardKinematics();
    human.forwardVelocity();
    mc_solver::SSMPFLConstraint * liveSafety = nullptr;
    for(auto * constraint : liveController.solver().constraints())
      if(auto * ssmPfl = dynamic_cast<mc_solver::SSMPFLConstraint *>(constraint)) liveSafety = ssmPfl;
    if(!liveSafety) throw std::runtime_error("missing live SSM+PFL constraint");
    mc_rtc::Configuration tracking;
    tracking.add("acquired", true);
    tracking.add("fresh", true);
    tracking.add("velocityValid", true);
    tracking.add("requiresFresh", true);
    tracking.add("age", 0.);
    const std::string trackingKey = "SMPLHTracking::human";
    liveController.datastore().make<mc_rtc::Configuration>(trackingKey, tracking);
    if(!liveController.run()) throw std::runtime_error("baseline live controller failed");
    const auto baseline = liveSafety->rowData();
    if(baseline.size() != 98) throw std::runtime_error("missing baseline live rows");

    std::vector<double> poseError(25, .01), rateError(25, .02);
    poseError[24] = .1;
    rateError[24] = .3;
    tracking.add("kalmanPoseError", poseError);
    tracking.add("kalmanRateError", rateError);
    tracking.add("age", .02);
    liveController.datastore().assign<mc_rtc::Configuration>(trackingKey, tracking);
    if(!liveController.run()) throw std::runtime_error("filtered live controller failed");
    const auto corrected = liveSafety->rowData();
    if(corrected.size() != baseline.size()) throw std::runtime_error("missing filtered live rows");
    for(size_t i = 0; i < corrected.size(); ++i)
      if(corrected[i].robotSpeedBudget >= baseline[i].robotSpeedBudget - .3)
        throw std::runtime_error("Kalman uncertainty did not reduce the robot speed budget");
  }

}
