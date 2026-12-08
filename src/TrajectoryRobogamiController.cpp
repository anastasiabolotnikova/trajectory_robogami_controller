#include "TrajectoryRobogamiController.h"

#include <mc_control/Contact.h>
#include <mc_rbdyn/GripperSurface.h>
#include <mc_rbdyn/RobotLoader.h>
#include <mc_rbdyn/rpy_utils.h>
#include <mc_rtc/constants.h>
#include <mc_solver/ContactConstraint.h>
#include <mc_solver/KinematicsConstraint.h>
#include <mc_tasks/PostureTask.h>

#include <cmath>

TrajectoryRobogamiController::TrajectoryRobogamiController(mc_rbdyn::RobotModulePtr rm,
                                                           double dt,
                                                           const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config)
{
  int numModules = config("numModules", 2);
  if(numModules < 1)
  {
    mc_rtc::log::error_and_throw("TrajectoryRobogamiController: numModules must be >= 1, got {}", numModules);
  }

  // Mounting place on the torso
  std::string placement = config("placement", std::string("back"));
  auto & torso = robots().robot("torso");
  if(placement == "chest") { mountSurface_ = "Front"; }
  else if(placement == "back") { mountSurface_ = "Back"; }
  else
  {
    mc_rtc::log::error_and_throw("TrajectoryRobogamiController: placement must be chest or back, got {}", placement);
  }

  // Module sizes, as in pbvs_robogami_controller: big at the base, small at the tip, medium in between
  auto moduleVariant = [numModules](int i) -> std::string
  {
    if(numModules == 1 || i == 1) { return "robogami_big"; }
    if(i == numModules) { return "robogami_small"; }
    return "robogami_medium";
  };
  std::map<std::string, mc_rbdyn::RobotModulePtr> robogamiModules;
  auto moduleKinematicsDamper = config("moduleKinematicsDamper", std::array<double, 3>{0.1, 0.01, 0.5});
  double moduleVelocityPercent = config("moduleVelocityPercent", 0.5);
  double modulePostureStiffness = config("modulePostureStiffness", 0.5);
  double modulePostureWeight = config("modulePostureWeight", 0.1);
  mc_rtc::Configuration dynamicsConfig = config("dynamics", mc_rtc::Configuration{});
  bool torqueLimits = dynamicsConfig("enabled", false);
  double rigidRadius = dynamicsConfig("rigidSurfaceRadius", 0.01);
  if(torqueLimits) { makeSurfaceRigid(torso, mountSurface_, rigidRadius); }
  for(int i = 1; i <= numModules; ++i)
  {
    std::string name = "robogami_" + std::to_string(i);
    moduleNames_.push_back(name);
    std::string variant = moduleVariant(i);
    auto & robogamiModule = robogamiModules[variant];
    if(!robogamiModule) { robogamiModule = mc_rbdyn::RobotLoader::get_robot_module(variant); }
    loadRobot(robogamiModule, name);

    // Joint limits, and with torque limits also motor torque limits
    if(torqueLimits)
    {
      for(const auto & surface : dynamicsConfig("rigidSurfaces", std::vector<std::string>{"Base", "Top", "Leg2", "Leg3",
                                                                                           "TopLeg2", "TopLeg3"}))
      {
        makeSurfaceRigid(robots().robot(name), surface, rigidRadius);
      }
      constraints_.push_back(moduleDynamics(name, dynamicsConfig));
    }
    else
    {
      constraints_.push_back(std::make_shared<mc_solver::KinematicsConstraint>(
          robots(), robots().robotIndex(name), dt, moduleKinematicsDamper, moduleVelocityPercent));
    }
    solver().addConstraintSet(*constraints_.back());

    // Leg-distance and plate-clearance limits of mc_robogami
    addDistanceLimits(name, name, robots().robotModule(robots().robotIndex(name)).essentialDistanceLimits());

    // Closed leg chains
    addContact(mc_control::Contact(name, name, "Leg2", "TopLeg2"));
    addContact(mc_control::Contact(name, name, "Leg3", "TopLeg3"));

    // Posture task
    auto postureTask = std::make_shared<mc_tasks::PostureTask>(solver(), robots().robotIndex(name),
                                                               modulePostureStiffness, modulePostureWeight);
    postureTask->name("FSM_" + postureTask->name());
    posture_tasks_[name] = postureTask;
    solver().addTask(postureTask);
  }

  // torso -> robogami_1 -> ... -> robogami_<numModules>
  mc_control::Contact torsoToFirstModule("torso", moduleNames_.front(), mountSurface_, "Base");
  std::vector<mc_control::Contact> moduleChainContacts;
  for(size_t i = 0; i + 1 < moduleNames_.size(); ++i)
  {
    moduleChainContacts.emplace_back(moduleNames_[i], moduleNames_[i + 1], "Top", "Base");
  }
  addContact(torsoToFirstModule);
  for(const auto & c : moduleChainContacts) { addContact(c); }

  auto contactId = [this](const mc_control::Contact & c)
  {
    mc_rbdyn::Contact rc(robots(), robots().robotIndex(*c.r1), robots().robotIndex(*c.r2), c.r1Surface, c.r2Surface,
                         c.friction);
    return rc.contactId(robots());
  };

  // Same contact set-up as pbvs_robogami_controller: leg and chain contacts as position-type contacts, the torso
  // mount as a velocity-type contact
  auto positionContactConstraint =
      std::make_shared<mc_solver::ContactConstraint>(dt, mc_solver::ContactConstraint::ContactType::Position);
  solver().addConstraintSet(*positionContactConstraint);
  constraints_.push_back(positionContactConstraint);
  for(const auto & name : moduleNames_)
  {
    contact_constraint_->contactConstr()->addVirtualContact(contactId({name, name, "Leg2", "TopLeg2"}));
    contact_constraint_->contactConstr()->addVirtualContact(contactId({name, name, "Leg3", "TopLeg3"}));
  }
  for(const auto & c : moduleChainContacts) { contact_constraint_->contactConstr()->addVirtualContact(contactId(c)); }
  positionContactConstraint->contactConstr()->addVirtualContact(contactId(torsoToFirstModule));

  if(torqueLimits)
  {
    for(const auto & m : motorTorques_)
    {
      logger().addLogEntry("torque_" + m.module + "_" + m.joint,
                           [this, &m]() { return robots().robot(m.module).mbc().jointTorque[m.jointIndex][0]; });
      logger().addLogEntry("torqueStallRatio_" + m.module + "_" + m.joint,
                           [this, &m]()
                           { return std::abs(robots().robot(m.module).mbc().jointTorque[m.jointIndex][0]) / m.stall; });
    }
  }
  else
  {
    mc_rtc::log::info("TrajectoryRobogamiController: torque limits disabled (dynamics/enabled is false)");
  }

  mc_rtc::log::success("TrajectoryRobogamiController init done ({} module(s), {} placement, mount surface {})",
                       numModules, placement, mountSurface_);
}

void TrajectoryRobogamiController::makeSurfaceRigid(mc_rbdyn::Robot & robot, const std::string & surface, double radius)
{
  // As in pbvs_robogami_controller: three points on a circle, each with two opposite friction cones, so that the
  // contact transmits a full wrench
  if(!robot.hasSurface(surface))
  {
    mc_rtc::log::warning("TrajectoryRobogamiController: no surface {} on {} to make rigid", surface, robot.name());
    return;
  }
  const auto & old = robot.surface(surface);
  std::vector<sva::PTransformd> points;
  for(double a : {mc_rtc::constants::PI / 2.0, mc_rtc::constants::PI * 7.0 / 6.0, mc_rtc::constants::PI * 11.0 / 6.0})
  {
    Eigen::Vector3d p(radius * std::cos(a), radius * std::sin(a), 0.0);
    points.emplace_back(Eigen::Matrix3d::Identity(), p);
    points.emplace_back(sva::RotX(mc_rtc::constants::PI), p);
  }
  robot.addSurface(std::make_shared<mc_rbdyn::GripperSurface>(surface, old.bodyName(), old.X_b_s(), old.materialName(),
                                                              points, sva::PTransformd::Identity(), 0.0),
                   false);
}

std::shared_ptr<mc_solver::DynamicsConstraint> TrajectoryRobogamiController::moduleDynamics(
    const std::string & module,
    const mc_rtc::Configuration & config)
{
  auto & robot = robots().robot(module);
  auto motors = config("motors", std::vector<std::string>{"l1", "l2", "l3"});
  double fraction = config("stallTorqueFraction", 0.5);
  double passiveTorque = config("passiveTorqueLimit", 0.0);
  if(fraction <= 0.0 || fraction > 1.0)
  {
    mc_rtc::log::error_and_throw("TrajectoryRobogamiController: dynamics/stallTorqueFraction must be in (0, 1], got {}",
                                 fraction);
  }
  auto & tl = robot.tl();
  auto & tu = robot.tu();
  std::vector<bool> isMotor(robot.mb().nrJoints(), false);
  for(const auto & j : motors)
  {
    auto i = robot.jointIndexByName(j);
    isMotor[i] = true;
    double stall = tu[i][0];
    motorTorques_.push_back({module, j, i, stall});
    tl[i][0] = -fraction * stall;
    tu[i][0] = fraction * stall;
  }
  for(int i = 1; i < robot.mb().nrJoints(); ++i)
  {
    if(isMotor[i] || robot.mb().joint(i).dof() == 0) { continue; }
    for(size_t k = 0; k < tl[i].size(); ++k)
    {
      tl[i][k] = -passiveTorque;
      tu[i][k] = passiveTorque;
    }
  }
  auto damper = config("damper", std::array<double, 3>{0.1, 0.01, 0.5});
  double velocityPercent = config("velocityPercent", 0.5);
  return std::make_shared<mc_solver::DynamicsConstraint>(robots(), robot.robotIndex(), solver().dt(), damper,
                                                         velocityPercent);
}

bool TrajectoryRobogamiController::run()
{
  return mc_control::fsm::Controller::run();
}

void TrajectoryRobogamiController::reset(const mc_control::ControllerResetData & reset_data)
{
  // Torso pose; the torso holds still (no sway in this scenario)
  Eigen::Vector3d torsoInitialRPY = config()("torsoInitialRPY", Eigen::Vector3d(0., 0., 0.));
  Eigen::Vector3d torsoInitialPosition = config()("torsoInitialPosition", Eigen::Vector3d(0., 0., 1.0));
  robots().robot("torso").posW(sva::PTransformd(mc_rbdyn::rpyToMat(torsoInitialRPY), torsoInitialPosition));

  if(!torsoTask_)
  {
    double torsoStiffness = config()("torsoStiffness", 1000.0);
    double torsoWeight = config()("torsoWeight", 10000.0);
    torsoTask_ = std::make_shared<mc_tasks::TransformTask>(robots().robot("torso").frame("torso"), torsoStiffness,
                                                            torsoWeight);
    solver().addTask(torsoTask_);
  }
  torsoTask_->target(robots().robot("torso").posW());

  auto placeOnTop = [this](const std::string & bottom, const std::string & bottomSurface, const std::string & top,
                           const std::string & topSurface)
  {
    auto & bottomRobot = robots().robot(bottom);
    auto & topRobot = robots().robot(top);
    sva::PTransformd X_0_s1 = bottomRobot.surface(bottomSurface).X_0_s(bottomRobot);
    sva::PTransformd X_s2_b = topRobot.surface(topSurface).X_b_s().inv();
    sva::PTransformd X_b_r2 = topRobot.X_b1_b2(topRobot.surface(topSurface).bodyName(), "base");
    topRobot.posW(X_b_r2 * X_s2_b * X_0_s1);
  };
  placeOnTop("torso", mountSurface_, moduleNames_.front(), "Base");
  for(size_t i = 0; i + 1 < moduleNames_.size(); ++i) { placeOnTop(moduleNames_[i], "Top", moduleNames_[i + 1], "Base"); }

  // The contacts take the modules' relative poses from here (resets the main robot to the configuration above)
  mc_control::fsm::Controller::reset({robot().mbc().q});

  // Low posture weights for the passive joints
  std::map<std::string, double> jointWeights = config()("moduleJointWeights", std::map<std::string, double>{});
  for(const auto & name : moduleNames_)
  {
    auto postureTask = getPostureTask(name);
    postureTask->jointWeights(jointWeights);
    for(const auto & jw : jointWeights) { gui()->removeElement({"Tasks", postureTask->name(), "Target"}, jw.first); }
  }
}
