#include <mc_rbdyn/RobotLoader.h>
#include <mc_solver/TVMQPSolver.h>
#include <mc_tvm/Robot.h>
#include "../src/KinovaPositionSSMPFLController.h"
#include <sch/S_Object/S_Sphere.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

int main(int argc, char ** argv)
{
  if(argc != 2) throw std::runtime_error("expected SSMPFL configuration path");
  mc_rtc::Configuration config;
  config.load(std::string(argv[1]));
  config("constraints")[0].remove("Geometry");
  config.remove("robots");
  config.add("PositionTask", mc_rtc::Configuration::fromYAMLData("Weight: 5.0\nStiffness: 2.0"));
  if(std::abs(config("PositionTask")("Weight", 0.0) - 5.0) > 1e-12)
    throw std::runtime_error("example position weight is not 5");
  if(std::abs(config("PositionTask")("Stiffness", 0.0) - 2.0) > 1e-12)
    throw std::runtime_error("example position stiffness is not 2");
  config("PositionTask").remove("Weight"); // Exercise the controller default separately.
  config("PositionTask").remove("Stiffness");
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
  auto displacedPosture = controller.robot().q();
  displacedPosture.at(controller.robot().jointIndexByName("joint_1")).at(0) += 0.1;
  posture->posture(displacedPosture);
  controller.reset({controller.robot().q()});
  if(posture->posture() != controller.robot().q())
    throw std::runtime_error("preferred posture was not anchored at reset");
  const Eigen::Vector3d initial = controller.robot().frame("tool_frame").position().translation();
  if((task->position() - initial).norm() > 1e-10)
    throw std::runtime_error("position target was not initialized to tool position");
  const Eigen::Vector3d initialTarget = initial + Eigen::Vector3d(0.1, 0.0, 0.0);
  const auto initialQ = controller.robot().q();
  task->position(initialTarget);
  if(!controller.run()) throw std::runtime_error("controller failed without a distance sample");
  if((task->position() - initialTarget).norm() > 1e-10 || controller.robot().q() != initialQ)
    throw std::runtime_error("missing distance sample changed the target or command");

  auto configureHuman = [](KinovaPositionSSMPFLController & controller)
  {
    auto & human = controller.robots().robot("ground");
    const auto & body = human.mb().body(0).name();
    for(auto * constraint : controller.solver().constraints())
    {
      auto * safety = dynamic_cast<mc_solver::SSMPFLConstraint *>(constraint);
      if(!safety) { continue; }
      for(const auto & [region, params] : safety->regions())
      {
        human.addConvex(region, body, std::make_shared<sch::S_Sphere>(0.05),
                        sva::PTransformd(Eigen::Vector3d(5., 0., 1.)));
      }
      safety->configureGeometry(human, mc_rtc::Configuration{});
      return safety;
    }
    throw std::runtime_error("SSM+PFL constraint is missing");
  };
  auto * safety = configureHuman(controller);
  auto tracking = mc_rtc::Configuration::fromYAMLData("acquired: true\nfresh: true\nage: 0.001");
  const std::string key = "SMPLHTracking::ground";
  controller.datastore().make<mc_rtc::Configuration>(key, tracking);
  if(!controller.run() || safety->measurements().size() != safety->pairs().size())
    throw std::runtime_error("geometry did not supply a complete batch");
  const auto beforeStaleQ = controller.robot().q();
  controller.datastore().get<mc_rtc::Configuration>(key).add("age", 1.);
  if(!controller.run() || controller.robot().q() != beforeStaleQ || !safety->measurements().empty())
    throw std::runtime_error("stale tracking did not clear rows and hold the command");
  controller.datastore().get<mc_rtc::Configuration>(key).add("age", 0.);
  if(!controller.run() || safety->measurements().empty())
    throw std::runtime_error("fresh tracking did not restore rows");
  controller.reset({controller.robot().q()});
  if(!safety->measurements().empty())
    throw std::runtime_error("controller reset left active safety rows");

  config("PositionTask").add("Weight", 7.5);
  config("PositionTask").add("Stiffness", 5.0);
  KinovaPositionSSMPFLController heldController(module, 0.001, config);
  heldController.reset({heldController.robot().q()});
  configureHuman(heldController);
  heldController.datastore().make<mc_rtc::Configuration>(key,
      mc_rtc::Configuration::fromYAMLData("acquired: true\nfresh: false\nage: 0.01"));
  auto * heldTask = dynamic_cast<mc_tasks::PositionTask *>(heldController.solver().tasks().front());
  if(!heldTask || std::abs(heldTask->weight() - 7.5) > 1e-12)
    throw std::runtime_error("configured position task weight was not applied");
  if(std::abs(heldTask->stiffness() - 5.0) > 1e-12)
    throw std::runtime_error("configured position task stiffness was not applied");
  const Eigen::Vector3d heldTarget = heldTask->position() + Eigen::Vector3d(0.02, 0.0, 0.0);
  heldTask->position(heldTarget);
  if(!heldController.run()) throw std::runtime_error("held-playback controller failed");
  if((heldTask->position() - heldTarget).norm() > 1e-10)
    throw std::runtime_error("held playback with valid zero velocity was rejected");

  // Make two priority-0 acceleration bounds contradictory for one tick.
  auto & tvmSolver = mc_solver::TVMQPSolver::from_solver(heldController.solver());
  auto acceleration = heldController.robot().tvmRobot().alphaD();
  auto lower = tvmSolver.problem().add(acceleration >= 1e6, {tvm::requirements::PriorityLevel(0)});
  auto upper = tvmSolver.problem().add(acceleration <= -1e6, {tvm::requirements::PriorityLevel(0)});
  const auto beforeFailureQ = heldController.robot().q();
  if(!heldController.run()) throw std::runtime_error("hard QP failure stopped the controller");
  if(heldController.robot().q() != beforeFailureQ || (heldTask->position() - heldTarget).norm() > 1e-10)
    throw std::runtime_error("hard QP failure changed the command or target");
  tvmSolver.problem().remove(*upper);
  tvmSolver.problem().remove(*lower);
  if(!heldController.run() || (heldTask->position() - heldTarget).norm() > 1e-10)
    throw std::runtime_error("hard QP did not recover after conflict removal");

}
