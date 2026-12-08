#include "RobogamiStirTrajectory.h"

#include "../TrajectoryRobogamiController.h"

#include <mc_rbdyn/rpy_utils.h>
#include <mc_rtc/constants.h>
#include <mc_rtc/gui/Button.h>
#include <mc_rtc/gui/ComboInput.h>
#include <mc_rtc/gui/Label.h>
#include <mc_rtc/gui/NumberInput.h>
#include <mc_rtc/gui/Point3D.h>
#include <mc_rtc/gui/Trajectory.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
constexpr double PI = mc_rtc::constants::PI;

/** Quintic smoothstep 6x^5 - 15x^4 + 10x^3 on [0, 1]: zero first and second derivatives at both ends */
double smoother(double x)
{
  x = std::max(0.0, std::min(1.0, x));
  return x * x * x * (x * (6.0 * x - 15.0) + 10.0);
}
} // namespace

void RobogamiStirTrajectory::configure(const mc_rtc::Configuration & config)
{
  config("robot", robot_);
  config("frame", frame_);
  config("shape", shape_);
  config("potDiameter", potDiameter_);
  config("wallClearance", wallClearance_);
  config("potShift", potShift_);
  if(config.has("diameter"))
  {
    mc_rtc::log::error_and_throw("[{}] diameter is derived: set potDiameter and wallClearance instead", name());
  }
  if(config.has("centerOffset"))
  {
    mc_rtc::log::error_and_throw("[{}] centerOffset was removed: use potShift (pot center along the arm from the tip)", name());
  }
  diameter_ = potDiameter_ - 2.0 * wallClearance_;
  config("period", period_);
  config("cycles", cycles_);
  config("rampDuration", rampDuration_);
  config("axisYawDeg", axisYawDeg_);
  config("stiffness", stiffness_);
  config("weight", weight_);
  config("feedForward", feedForward_);
  config("orientationStiffness", orientationStiffness_);
  config("orientationWeight", orientationWeight_);
  config("pathSamples", pathSamples_);
  if(shape_ != "circle" && shape_ != "eight")
  {
    mc_rtc::log::error_and_throw("[{}] shape must be circle or eight, got {}", name(), shape_);
  }
  if(wallClearance_ < 0.0 || diameter_ <= 0.0)
  {
    mc_rtc::log::error_and_throw("[{}] need 0 <= wallClearance < potDiameter / 2", name());
  }
  if(period_ <= 0.0 || cycles_ <= 0.0 || rampDuration_ < 0.0 || pathSamples_ < 8)
  {
    mc_rtc::log::error_and_throw("[{}] invalid period, cycles, rampDuration or pathSamples", name());
  }
  if(config.has("torsoMotion"))
  {
    auto tm = config("torsoMotion");
    tm("enabled", torsoMotion_);
    tm("translation", torsoAmpT_);
    tm("rotationDeg", torsoAmpRDeg_);
    if(tm.has("periods")) { std::vector<double> v = tm("periods"); for(int i = 0; i < 6 && i < (int)v.size(); ++i) torsoPeriods_(i) = v[i]; }
    if(tm.has("phases")) { std::vector<double> v = tm("phases"); for(int i = 0; i < 6 && i < (int)v.size(); ++i) torsoPhases_(i) = v[i]; }
    tm("rampDuration", torsoRamp_);
  }
  nextShape_ = shape_;
  nextPeriod_ = period_;
  nextAxisYawDeg_ = axisYawDeg_;
  nextCycles_ = cycles_;
}

double RobogamiStirTrajectory::tau(double t) const
{
  if(t <= 0.0) { return 0.0; }
  if(rampDuration_ <= 0.0) { return t; }
  if(t >= rampDuration_) { return t - 0.5 * rampDuration_; }
  // integral of the quintic smoothstep: x^6 - 3 x^5 + 2.5 x^4 (0.5 at x = 1)
  double x = t / rampDuration_;
  return rampDuration_ * x * x * x * x * (x * (x - 3.0) + 2.5);
}

double RobogamiStirTrajectory::amplitude(double t) const
{
  if(rampDuration_ <= 0.0) { return 0.5 * diameter_; }
  return 0.5 * diameter_ * smoother(t / rampDuration_);
}

Eigen::Vector2d RobogamiStirTrajectory::unitShape(double phi) const
{
  if(shape_ == "circle") { return {std::cos(phi), std::sin(phi)}; }
  return {std::sin(phi), std::sin(phi) * std::cos(phi)};
}

Eigen::Vector3d RobogamiStirTrajectory::point(double t) const
{
  double phi = 2.0 * PI * tau(t) / period_;
  Eigen::Vector2d q = amplitude(t) * unitShape(phi);
  double yaw = axisYawDeg_ * PI / 180.0;
  double c = std::cos(yaw), s = std::sin(yaw);
  return center_ + Eigen::Vector3d(c * q.x() - s * q.y(), s * q.x() + c * q.y(), 0.0);
}

Eigen::Vector3d RobogamiStirTrajectory::fullSize(double phi) const
{
  Eigen::Vector2d q = 0.5 * diameter_ * unitShape(phi);
  double yaw = axisYawDeg_ * PI / 180.0;
  double c = std::cos(yaw), s = std::sin(yaw);
  return center_ + Eigen::Vector3d(c * q.x() - s * q.y(), s * q.x() + c * q.y(), 0.0);
}

Eigen::Vector3d RobogamiStirTrajectory::targetAt(double dt) const
{
  switch(mode_)
  {
    case Mode::Pattern:
      return point(t_ + dt);
    case Mode::Returning:
    {
      double sigma = rampDuration_ > 0.0 ? smoother((returnTime_ + dt) / rampDuration_) : 1.0;
      Eigen::Vector3d from = returnFromPattern_ ? point(t_ + dt) : returnFrom_;
      return (1.0 - sigma) * from + sigma * center_;
    }
    case Mode::Holding:
    default:
      return center_;
  }
}

void RobogamiStirTrajectory::rebuildPath()
{
  path_.clear();
  wall_.clear();
  for(int i = 0; i <= pathSamples_; ++i)
  {
    double phi = 2.0 * PI * i / pathSamples_;
    path_.push_back(fullSize(phi));
    wall_.push_back(center_ + 0.5 * potDiameter_ * Eigen::Vector3d(std::cos(phi), std::sin(phi), 0.0));
  }
}

void RobogamiStirTrajectory::resetMetrics()
{
  n_ = 0;
  sumE2_ = sumXY2_ = sumZ2_ = sumP2_ = 0.0;
  maxE_ = maxZ_ = maxP_ = 0.0;
  minWallMargin_ = 0.5 * potDiameter_;
  nOutside_ = 0;
}

void RobogamiStirTrajectory::startRun()
{
  shape_ = nextShape_;
  period_ = nextPeriod_;
  axisYawDeg_ = nextAxisYawDeg_;
  cycles_ = nextCycles_;
  rebuildPath();
  resetMetrics();
  t_ = 0.0;
  mode_ = Mode::Pattern;
  runActive_ = true;
  ++run_;
  mc_rtc::log::info("[{}] run {}: {} ({:.0f} mm in a {:.0f} mm pot), period {:.1f} s, axis yaw {:.0f} deg, {} cycles after "
                    "a {:.1f} s ramp",
                    name(), run_, shape_, 1000.0 * diameter_, 1000.0 * potDiameter_, period_, axisYawDeg_, cycles_,
                    rampDuration_);
}

void RobogamiStirTrajectory::returnToCenter(bool startAfter)
{
  if(mode_ == Mode::Returning)
  {
    startAfterReturn_ = startAfter; // keep the blend that is under way
    return;
  }
  if(mode_ == Mode::Holding)
  {
    if(startAfter) { startRun(); } // already at the center
    return;
  }
  // From a pattern: the pattern keeps running while it fades out
  if(runActive_ && n_ > 0) { mc_rtc::log::warning("[{}] run {} interrupted: {}", name(), run_, summary()); }
  runActive_ = false;
  returnFromPattern_ = true;
  returnTime_ = 0.0;
  startAfterReturn_ = startAfter;
  mode_ = Mode::Returning;
}

double RobogamiStirTrajectory::rms(double s) const
{
  return n_ ? std::sqrt(s / static_cast<double>(n_)) : 0.0;
}

std::string RobogamiStirTrajectory::summary() const
{
  return fmt::format("{:.1f} cycles of {} (pattern {:.0f} mm in a {:.0f} mm pot, period {:.1f} s, axis yaw {:.0f} deg): "
                     "tracking error RMS {:.1f} mm, max {:.1f} mm; path error RMS {:.1f} mm, max {:.1f} mm; horizontal "
                     "RMS {:.1f} mm; vertical RMS {:.1f} mm, max {:.1f} mm; smallest wall margin {:.1f} mm, outside the "
                     "pot {:.1f} % of the time",
                     std::max(0.0, std::min(cycles_, (t_ - rampDuration_) / period_)), shape_, 1000.0 * diameter_,
                     1000.0 * potDiameter_, period_, axisYawDeg_, 1000.0 * rms(sumE2_), 1000.0 * maxE_,
                     1000.0 * rms(sumP2_), 1000.0 * maxP_, 1000.0 * rms(sumXY2_), 1000.0 * rms(sumZ2_), 1000.0 * maxZ_,
                     1000.0 * minWallMargin_, n_ ? 100.0 * nOutside_ / n_ : 0.0);
}

void RobogamiStirTrajectory::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<TrajectoryRobogamiController &>(ctl_);
  robotName_ = robot_.empty() ? ctl.moduleNames().back() : robot_;
  auto & frame = ctl.robots().robot(robotName_).frame(frame_);

  const sva::PTransformd X_0_ee = frame.position();
  const Eigen::Vector3d tip = X_0_ee.translation();
  // Pot center: potShift along the arm, horizontally, away from the body; stirring plane at the tip's height
  Eigen::Vector2d along = (tip - ctl.robots().robot(ctl.moduleNames().front()).posW().translation()).head<2>();
  if(along.norm() < 1e-3)
  {
    if(potShift_ != 0.0)
    {
      mc_rtc::log::warning("[{}] the arm has no horizontal direction (tip above its base): potShift ignored", name());
    }
    along = Eigen::Vector2d::Zero();
  }
  else { along.normalize(); }
  center_ = tip + potShift_ * Eigen::Vector3d(along.x(), along.y(), 0.0);
  // sva stores E = R^T: the frame's z axis in world coordinates is the third row of E
  startZ_ = X_0_ee.rotation().row(2).transpose();

  task_ = std::make_shared<mc_tasks::PositionTask>(frame, stiffness_, weight_);
  task_->name("StirPosition");
  task_->position(center_);
  ctl.solver().addTask(task_);
  if(orientationWeight_ > 0.0)
  {
    orientationTask_ = std::make_shared<mc_tasks::OrientationTask>(frame, orientationStiffness_, orientationWeight_);
    orientationTask_->name("StirOrientation");
    orientationTask_->orientation(X_0_ee.rotation());
    ctl.solver().addTask(orientationTask_);
  }
  target_ = tip;
  mc_rtc::log::info("[{}] tip of {}/{} at {}; pot center {:.0f} mm further along the arm: {}", name(), robotName_,
                    frame_, tip.transpose(), 1000.0 * potShift_, center_.transpose());
  rebuildPath();
  resetMetrics();
  if((center_ - tip).norm() < 1e-6) { startRun(); }
  else
  {
    // Move the tip to the pot center first, then start the first run
    mode_ = Mode::Returning;
    returnFromPattern_ = false;
    returnFrom_ = tip;
    returnTime_ = 0.0;
    startAfterReturn_ = true;
  }

  if(torsoMotion_)
  {
    if(!ctl.torsoTask()) { mc_rtc::log::error_and_throw("[{}] torsoMotion needs the controller's torso task", name()); }
    torsoStart_ = ctl.torsoTask()->target();
    mc_rtc::log::info("[{}] user motion on: +-{} m (x y z), +-{} deg (roll pitch yaw), periods {} s", name(),
                      torsoAmpT_.transpose(), torsoAmpRDeg_.transpose(), torsoPeriods_.transpose());
  }
  stateTime_ = 0.0;

  auto & logger = ctl.logger();
  logger.addLogEntry("Stir_torsoOffset", this, [this]() -> const Eigen::Vector3d & { return torsoOffsetT_; });
  logger.addLogEntry("Stir_torsoOffsetRPY", this, [this]() -> const Eigen::Vector3d & { return torsoOffsetRDeg_; });
  logger.addLogEntry("Stir_target", this, [this]() -> const Eigen::Vector3d & { return target_; });
  logger.addLogEntry("Stir_position", this, [this]() -> const Eigen::Vector3d & { return position_; });
  logger.addLogEntry("Stir_error", this, [this]() -> const Eigen::Vector3d & { return error_; });
  logger.addLogEntry("Stir_errorNorm", this, [this]() { return error_.norm(); });
  logger.addLogEntry("Stir_errorHorizontal", this, [this]() { return error_.head<2>().norm(); });
  logger.addLogEntry("Stir_errorVertical", this, [this]() { return error_.z(); });
  logger.addLogEntry("Stir_pathError", this, [this]() { return pathError_; });
  logger.addLogEntry("Stir_wallMargin", this, [this]() { return wallMargin_; });
  logger.addLogEntry("Stir_tiltChangeDeg", this, [this]() { return tiltChangeDeg_; });
  logger.addLogEntry("Stir_phaseCycles", this, [this]() { return mode_ == Mode::Pattern ? tau(t_) / period_ : 0.0; });
  logger.addLogEntry("Stir_mode", this, [this]() { return static_cast<double>(static_cast<int>(mode_)); });
  logger.addLogEntry("Stir_shape", this, [this]() { return shape_ == "circle" ? 0.0 : 1.0; });
  logger.addLogEntry("Stir_run", this, [this]() { return static_cast<double>(run_); });
  logger.addLogEntry("Stir_measuring", this, [this]() { return measuring_ ? 1.0 : 0.0; });

  auto & gui = *ctl.gui();
  gui.addElement(
      this, {"Stir", "Control"},
      mc_rtc::gui::ComboInput(
          "Shape", {"circle", "eight"}, [this]() { return nextShape_; },
          [this](const std::string & s)
          {
            if(s == nextShape_ && mode_ != Mode::Holding) { return; }
            nextShape_ = s;
            returnToCenter(true);
          }),
      mc_rtc::gui::NumberInput(
          "Period [s] (next run)", [this]() { return nextPeriod_; },
          [this](double v)
          {
            if(v > 0.0) { nextPeriod_ = v; }
          }),
      mc_rtc::gui::NumberInput(
          "Axis yaw [deg] (next run)", [this]() { return nextAxisYawDeg_; }, [this](double v) { nextAxisYawDeg_ = v; }),
      mc_rtc::gui::NumberInput(
          "Cycles (next run)", [this]() { return nextCycles_; },
          [this](double v)
          {
            if(v > 0.0) { nextCycles_ = v; }
          }),
      mc_rtc::gui::Button("Start / restart", [this]() { returnToCenter(true); }),
      mc_rtc::gui::Button("Return to center", [this]() { returnToCenter(false); }));
  gui.addElement(this, {"Stir"},
                 mc_rtc::gui::Label("Mode",
                                    [this]()
                                    {
                                      const char * m = mode_ == Mode::Pattern     ? "pattern"
                                                       : mode_ == Mode::Returning ? "moving to pot center"
                                                                                  : "holding at center";
                                      return fmt::format("run {}: {} ({}, {:.1f} s, yaw {:.0f} deg)", run_, m, shape_,
                                                         period_, axisYawDeg_);
                                    }),
                 mc_rtc::gui::Label("Phase [cycles]",
                                    [this]()
                                    { return fmt::format("{:.2f}", mode_ == Mode::Pattern ? tau(t_) / period_ : 0.0); }),
                 mc_rtc::gui::Label("Tracking error [mm]", [this]() { return fmt::format("{:.1f}", 1000.0 * error_.norm()); }),
                 mc_rtc::gui::Label("Tracking RMS / max [mm]",
                                    [this]() { return fmt::format("{:.1f} / {:.1f}", 1000.0 * rms(sumE2_), 1000.0 * maxE_); }),
                 mc_rtc::gui::Label("Path RMS / max [mm]",
                                    [this]() { return fmt::format("{:.1f} / {:.1f}", 1000.0 * rms(sumP2_), 1000.0 * maxP_); }),
                 mc_rtc::gui::Label("Vertical RMS [mm]", [this]() { return fmt::format("{:.1f}", 1000.0 * rms(sumZ2_)); }),
                 mc_rtc::gui::Label("Wall margin now / smallest [mm]",
                                    [this]() { return fmt::format("{:.1f} / {:.1f}", 1000.0 * wallMargin_,
                                                                  1000.0 * minWallMargin_); }),
                 mc_rtc::gui::Trajectory("Pot wall", mc_rtc::gui::LineConfig(mc_rtc::gui::Color(0.2, 0.2, 0.2), 0.003),
                                         [this]() -> const std::vector<Eigen::Vector3d> & { return wall_; }),
                 mc_rtc::gui::Trajectory("Pattern", mc_rtc::gui::LineConfig(mc_rtc::gui::Color(0.6, 0.6, 0.6), 0.002),
                                         [this]() -> const std::vector<Eigen::Vector3d> & { return path_; }),
                 mc_rtc::gui::Trajectory("End-effector trace",
                                         mc_rtc::gui::LineConfig(mc_rtc::gui::Color(0.12, 0.37, 0.66), 0.002),
                                         [this]() -> const Eigen::Vector3d & { return position_; }),
                 mc_rtc::gui::Point3D("Target", mc_rtc::gui::PointConfig(mc_rtc::gui::Color(0.75, 0.3, 0.3), 0.01),
                                      [this]() -> const Eigen::Vector3d & { return target_; }));
}

bool RobogamiStirTrajectory::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<TrajectoryRobogamiController &>(ctl_);
  const double dt = ctl.solver().dt();
  if(torsoMotion_)
  {
    // User motion: offset of the torso in its start frame, faded in; the pot (center_) stays where it is
    stateTime_ += dt;
    const double g = smoother(torsoRamp_ > 0.0 ? stateTime_ / torsoRamp_ : 1.0);
    Eigen::Vector6d o;
    for(int i = 0; i < 6; ++i) { o(i) = std::sin(2.0 * PI * stateTime_ / torsoPeriods_(i) + torsoPhases_(i)); }
    torsoOffsetT_ = g * torsoAmpT_.cwiseProduct(o.head<3>());
    torsoOffsetRDeg_ = g * torsoAmpRDeg_.cwiseProduct(o.tail<3>());
    const Eigen::Vector3d r = torsoOffsetRDeg_ * PI / 180.0;
    // X_0_torso = X_start_torso * X_0_start: offset expressed in the torso's start frame
    const sva::PTransformd X_off(mc_rbdyn::rpyToMat(r), torsoOffsetT_);
    ctl.torsoTask()->target(X_off * torsoStart_);
  }
  const auto & frame = ctl.robots().robot(robotName_).frame(frame_);
  const sva::PTransformd X_0_ee = frame.position();
  position_ = X_0_ee.translation();

  // Errors of the target commanded in the previous step against the position reached by it
  error_ = target_ - position_;
  pathError_ = std::numeric_limits<double>::infinity();
  for(const auto & p : path_) { pathError_ = std::min(pathError_, (position_ - p).norm()); }
  Eigen::Vector3d z = X_0_ee.rotation().row(2).transpose();
  tiltChangeDeg_ = std::acos(std::max(-1.0, std::min(1.0, z.dot(startZ_)))) * 180.0 / PI;
  wallMargin_ = 0.5 * potDiameter_ - (position_ - center_).head<2>().norm();

  measuring_ = mode_ == Mode::Pattern && t_ > rampDuration_;
  if(measuring_)
  {
    double e = error_.norm(), ez = std::abs(error_.z());
    ++n_;
    sumE2_ += e * e;
    sumXY2_ += error_.head<2>().squaredNorm();
    sumZ2_ += ez * ez;
    sumP2_ += pathError_ * pathError_;
    maxE_ = std::max(maxE_, e);
    maxZ_ = std::max(maxZ_, ez);
    maxP_ = std::max(maxP_, pathError_);
    minWallMargin_ = std::min(minWallMargin_, wallMargin_);
    if(wallMargin_ < 0.0) { ++nOutside_; }
  }

  // Advance the trajectory
  switch(mode_)
  {
    case Mode::Pattern:
      t_ += dt;
      if(t_ - rampDuration_ >= cycles_ * period_)
      {
        mc_rtc::log::success("[{}] run {}: {}", name(), run_, summary());
        runActive_ = false; // the metrics of the finished run stay in the GUI until the next run starts
        returnToCenter(false);
        if(!firstRunDone_)
        {
          firstRunDone_ = true;
          output("OK");
        }
      }
      break;
    case Mode::Returning:
      returnTime_ += dt;
      if(returnFromPattern_) { t_ += dt; }
      if(returnTime_ >= rampDuration_)
      {
        if(startAfterReturn_) { startRun(); }
        else { mode_ = Mode::Holding; }
      }
      break;
    case Mode::Holding:
      break;
  }

  target_ = targetAt(0.0);
  task_->position(target_);
  if(feedForward_ && mode_ != Mode::Holding)
  {
    // Central differences of the analytic target (exact to O(h^2))
    const double h = 1e-3;
    Eigen::Vector3d pp = targetAt(h), pm = targetAt(-h);
    task_->refVel((pp - pm) / (2.0 * h));
    task_->refAccel((pp - 2.0 * target_ + pm) / (h * h));
  }
  else
  {
    task_->refVel(Eigen::Vector3d::Zero());
    task_->refAccel(Eigen::Vector3d::Zero());
  }
  return firstRunDone_;
}

void RobogamiStirTrajectory::teardown(mc_control::fsm::Controller & ctl)
{
  if(runActive_ && n_ > 0) { mc_rtc::log::warning("[{}] run {} interrupted: {}", name(), run_, summary()); }
  ctl.solver().removeTask(task_);
  if(orientationTask_) { ctl.solver().removeTask(orientationTask_); }
  ctl.logger().removeLogEntries(this);
  ctl.gui()->removeElements(this);
}

EXPORT_SINGLE_STATE("RobogamiStirTrajectory", RobogamiStirTrajectory)
