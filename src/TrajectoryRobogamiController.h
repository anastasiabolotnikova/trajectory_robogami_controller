#pragma once

#include <mc_control/fsm/Controller.h>
#include <mc_control/mc_controller.h>
#include <mc_solver/DynamicsConstraint.h>
#include <mc_tasks/TransformTask.h>

#include "api.h"

#include <string>
#include <vector>

/** A Robogami arm of numModules modules (big at the base, small at the tip) mounted on the torso at the chest or the
 * back, built as in pbvs_robogami_controller (closed leg chains, module stacking, optional motor torque limits). The
 * torso holds still; the FSM stretches the arm out and then drives its end-effector along a stirring trajectory
 * (state RobogamiStirTrajectory). */
struct TrajectoryRobogamiController_DLLAPI TrajectoryRobogamiController : public mc_control::fsm::Controller
{
  TrajectoryRobogamiController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  bool run() override;

  void reset(const mc_control::ControllerResetData & reset_data) override;

  /** Names of the robogami modules in chain order: {"robogami_1", ..., "robogami_<numModules>"} */
  const std::vector<std::string> & moduleNames() const { return moduleNames_; }

  /** Torso surface the first module is mounted on ("Front" for the chest, "Back" for the back) */
  const std::string & mountSurface() const { return mountSurface_; }

  /** Task holding the torso pose (states may move its target, e.g. to simulate user motion) */
  const std::shared_ptr<mc_tasks::TransformTask> & torsoTask() const { return torsoTask_; }

private:
  std::vector<std::string> moduleNames_;
  std::string mountSurface_ = "Back";

  std::shared_ptr<mc_tasks::TransformTask> torsoTask_;

  /** Torque limits: replace a surface by a gripper surface that transmits a full wrench */
  void makeSurfaceRigid(mc_rbdyn::Robot & robot, const std::string & surface, double radius);
  /** Torque limits: dynamics constraint with the motors at stallTorqueFraction of their URDF effort and the passive
   * joints unactuated */
  std::shared_ptr<mc_solver::DynamicsConstraint> moduleDynamics(const std::string & module,
                                                                const mc_rtc::Configuration & config);
  struct MotorTorque
  {
    std::string module;
    std::string joint;
    size_t jointIndex;
    double stall;
  };
  std::vector<MotorTorque> motorTorques_;
};
