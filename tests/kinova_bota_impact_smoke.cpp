#include "../src/BotaSample.h"
#include "../src/KinovaPositionSSMPFLController.h"
#include <mc_rbdyn/RobotLoader.h>
#include <stdexcept>

int main()
{
  constexpr double dt = 0.001;
  auto module = mc_rbdyn::RobotLoader::get_robot_module("KinovaBota");
  // Use a real composed robot model to register a synthetic fixture along its
  // flange normal. The test does not connect to the physical robot or sensor.
  auto robots = mc_rbdyn::loadRobot(*module);
  auto & robot = robots->robot();
  const std::string body = "bft_sens_ecat_m8_wrench";
  const auto & pose = robot.bodyPosW(body);
  const Eigen::Vector3d axis = pose.rotation().transpose().col(2);
  const Eigen::Vector3d home = pose.translation();
  const Eigen::Vector3d face = home + .025 * axis;
  auto config = mc_rtc::Configuration::fromYAMLData(R"(
SensorImpact:
  Source: Bota
  Body: bft_sens_ecat_m8_wrench
  Point: [0, 0, 0]
  Link: joint_7
  Region: right_hand
  FixtureRadius: 0.04
  FixtureThickness: 0.01
  Clearance: 0.025
  TargetPenetration: 0.003
  MaxTravel: 0.005
  PositionTolerance: 0.002
  OrientationToleranceRad: 0.1
  LateralToleranceM: 0.01
  ContactForceN: 2.0
  ReleaseForceN: 1.0
  MaxForceN: 20.0
  PauseBeforeApproach: true
PositionTask: {Weight: 50, Stiffness: 10}
PostureTask: {Weight: 0.01, Stiffness: 25}
SSMPFL: {MaxSampleAgeSeconds: 0.1, MaxModelWitnessErrorM: 0.1}
constraints:
  - type: ssmPfl
    Links: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6, joint_7]
    StoppingTimeSeconds: 0.5
    MassFormulation: directional
    Regions:
      right_hand: {ForceMaxN: 10.0, StiffnessNPerM: 75000, DistanceMarginM: 0.05}
)");
  config("SensorImpact").add("FixtureFace", face);
  config("SensorImpact").add("FixtureAxis", axis);
  KinovaPositionSSMPFLController controller(module, dt, config);
  controller.reset({controller.robot().q()});
  const auto rest = controller.robot().q();
  if(!controller.run() || controller.robot().q() != rest)
    throw std::runtime_error("Hardware trial moved with no sensor data");
  auto & sample = controller.datastore().make<BotaSample>(BotaSample::key);
  sample.valid = true;
  sample.age = 0;
  for(int tick = 0; tick < 120; ++tick)
  {
    ++sample.timestamp;
    if(!controller.run() || controller.robot().q() != rest)
      throw std::runtime_error("Hardware trial moved before Start");
  }
  if(!controller.gui()->handleRequest({"SensorImpact"}, "Start", {}))
    throw std::runtime_error("Missing trial Start action");
  auto * task = dynamic_cast<mc_tasks::PositionTask *>(controller.solver().tasks().front());
  if(!task) throw std::runtime_error("Missing impact position task");
  for(int tick = 0; tick < 2000; ++tick)
  {
    ++sample.timestamp;
    controller.realRobot().mbc() = controller.robot().mbc();
    if(!controller.run() || (task->position() - home).norm() > 1e-8)
      throw std::runtime_error("PreImpactHold did not stop before Approach");
  }
  if(!controller.gui()->handleRequest({"SensorImpact"}, "Continue to Approach", {}))
    throw std::runtime_error("Missing Continue to Approach action");
  bool approached = false;
  for(int tick = 0; tick < 6000; ++tick)
  {
    ++sample.timestamp;
    controller.realRobot().mbc() = controller.robot().mbc();
    const auto point = controller.realRobot().bodyPosW(body).translation();
    if((task->position() - (face + .003 * axis)).norm() < 1e-8) { approached = true; }
    if(approached && axis.dot(face - point) < .001)
    {
      // A compressive force expressed in the sensor frame at the registered face.
      auto & sensor = controller.robot().data()->forceSensors[controller.robot().data()->forceSensorsIndex.at("BotaForceSensor")];
      sensor.wrench(sva::ForceVecd(Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, -3.0)));
      if(!controller.run() || (task->position() - home).norm() > 1e-8)
        throw std::runtime_error("Bota contact did not trigger retraction");
      sample.valid = false;
      if(controller.run()) throw std::runtime_error("Sensor dropout during motion did not stop hardware control");
      return 0;
    }
    if(!controller.run()) throw std::runtime_error("Hardware approach failed before synthetic contact");
  }
  throw std::runtime_error("Hardware trial did not reach its registered fixture");
}
