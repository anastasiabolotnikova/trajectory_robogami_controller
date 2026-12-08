#pragma once

#include <mc_control/fsm/State.h>
#include <mc_tasks/OrientationTask.h>
#include <mc_tasks/PositionTask.h>

#include <vector>

/** Stirring: the end-effector follows a circle or a figure-eight in a horizontal plane (world xy) at the height it has
 * when the state starts, as if stirring in a pot of diameter potDiameter. The pattern stays inside the pot: its size
 * (diameter) is potDiameter - 2 wallClearance, so that the spoon keeps wallClearance from the wall when on target.
 *
 * The pot center is potShift behind the tip of the arm (the frame, endEffector of the last module) as it is when the
 * state starts, i.e. once the arm has settled in its start posture: shifted horizontally along the arm, away from the
 * body (from the base of the first module towards the tip). The stirring plane is at the tip's height. The tip first
 * moves to the pot center (same smooth blend as a return, over rampDuration), then the first run starts.
 *
 * A pattern run starts at the center: amplitude and speed ramp up smoothly over rampDuration, then `cycles` full-size
 * cycles follow. At the end of a run, or when the user switches the pattern or asks for a return, the target blends
 * back to the center over rampDuration (position, velocity and acceleration stay continuous) and holds there. The state
 * outputs "OK" after the first run and keeps running, so that the GUI (category Stir/Control, e.g. the mc_rtc panel in
 * RViz) can start further runs:
 *   Shape                      circle or eight; changing it returns to the center and starts a run of the new shape
 *   Period, Axis yaw, Cycles   used by the next run
 *   Start / restart            return to the center (if needed) and start a run with the current settings
 *   Return to center           return to the center and hold
 *
 * Shapes (A = diameter / 2 = potDiameter / 2 - wallClearance, phi = 2 pi tau / period, tau = warped time):
 *   circle  center + A (cos phi, sin phi)              (the ramp turns it into an outward spiral at the start)
 *   eight   center + A (sin phi, sin phi cos phi)      (Gerono lemniscate: 2A long, A wide, crosses the center)
 * rotated by axisYawDeg about the vertical; both reach at most A from the center. The position task gets the analytic
 * velocity and acceleration of the target as feed-forward (feedForward: true).
 *
 * Pot check: the wall margin is potDiameter / 2 minus the horizontal distance of the end-effector from the pot center;
 * a negative margin means the spoon is at or beyond the wall.
 *
 * Logged (prefix Stir_): target, position, error (target - position) and its norm, horizontal and vertical error,
 * path error (distance from the end-effector to the closest point of the full-size pattern, independent of timing),
 * wall margin, change of the end-effector's tilt since the start, phase in cycles, mode (0 pattern, 1 returning,
 * 2 holding), shape (0 circle, 1 eight), run number, and whether the sample counts for the metrics. Metrics (RMS and
 * max of the tracking, path and vertical errors, smallest wall margin, share of time outside the pot) cover the
 * full-size cycles of one run; they are printed at the end of each run (or when a run is interrupted) and shown in
 * the GUI.
 *
 * User motion (torsoMotion.enabled: true): the torso, held by the controller's torso task, moves about its start pose
 * while the pot stays fixed in the world, so the arm has to compensate. Each of the six coordinates of the torso,
 * expressed in its start frame (x, y, z translation; roll, pitch, yaw about its own axes), follows
 * amplitude * sin(2 pi t / period + phase), faded in with a smoothstep over torsoMotion.rampDuration from the start of
 * the state (the approach to the pot and the first ramp come after it). Logged: Stir_torsoOffset (translation, m) and
 * Stir_torsoOffsetRPY (deg). */
struct RobogamiStirTrajectory : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  enum class Mode
  {
    Pattern,
    Returning,
    Holding
  };

  // Configuration (shape_, period_, axisYawDeg_, cycles_ are those of the current run; next* those of the next run)
  std::string robot_; // empty: the last module of the arm
  std::string frame_ = "endEffector";
  std::string shape_ = "circle"; // circle or eight
  double potDiameter_ = 0.18; // m
  double wallClearance_ = 0.02; // m, distance of the pattern from the wall
  double potShift_ = 0.02; // m, pot center behind the tip, along the arm (negative: towards the body)
  double diameter_ = 0.14; // m, pattern size = potDiameter - 2 wallClearance (set in configure)
  double period_ = 6.0; // s per cycle (7 cm/s on the 14 cm circle)
  double cycles_ = 5.0; // full-size cycles after the ramp
  double rampDuration_ = 2.0; // s
  double axisYawDeg_ = 90.0; // rotation of the pattern about the vertical, deg (90: eight's long axis sideways)
  double stiffness_ = 50.0;
  double weight_ = 1000.0;
  bool feedForward_ = true;
  double orientationStiffness_ = 10.0;
  double orientationWeight_ = 0.0; // 0: orientation free
  int pathSamples_ = 720;
  // User (torso) motion
  bool torsoMotion_ = false;
  Eigen::Vector3d torsoAmpT_ = Eigen::Vector3d(0.10, 0.05, 0.03); // m
  Eigen::Vector3d torsoAmpRDeg_ = Eigen::Vector3d(5.0, 10.0, 10.0); // roll, pitch, yaw, deg
  Eigen::Vector6d torsoPeriods_ = (Eigen::Vector6d() << 9.0, 7.0, 5.0, 11.0, 8.0, 13.0).finished(); // s
  Eigen::Vector6d torsoPhases_ = (Eigen::Vector6d() << 0.0, 1.3, 2.1, 0.7, 3.9, 5.2).finished(); // rad
  double torsoRamp_ = 3.0; // s
  sva::PTransformd torsoStart_ = sva::PTransformd::Identity();
  double stateTime_ = 0.0;
  Eigen::Vector3d torsoOffsetT_ = Eigen::Vector3d::Zero(), torsoOffsetRDeg_ = Eigen::Vector3d::Zero();
  std::string nextShape_;
  double nextPeriod_ = 6.0, nextAxisYawDeg_ = 90.0, nextCycles_ = 5.0;

  // Runtime
  std::shared_ptr<mc_tasks::PositionTask> task_;
  std::shared_ptr<mc_tasks::OrientationTask> orientationTask_;
  std::string robotName_;
  Eigen::Vector3d center_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d startZ_ = Eigen::Vector3d::UnitZ();
  Mode mode_ = Mode::Pattern;
  double t_ = 0.0; // time in the current run
  double returnTime_ = 0.0; // time since the return to the center started
  bool returnFromPattern_ = false; // the pattern keeps running (fading out) during the return
  Eigen::Vector3d returnFrom_ = Eigen::Vector3d::Zero(); // fixed start of a return from a hold
  bool startAfterReturn_ = false;
  bool firstRunDone_ = false;
  bool runActive_ = false; // a run is under way and has not completed its cycles
  int run_ = 0;
  std::vector<Eigen::Vector3d> path_;
  std::vector<Eigen::Vector3d> wall_;
  Eigen::Vector3d target_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d position_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d error_ = Eigen::Vector3d::Zero();
  double pathError_ = 0.0;
  double tiltChangeDeg_ = 0.0;
  double wallMargin_ = 0.0;
  bool measuring_ = false;

  // Metrics over the full-size cycles of the current run
  size_t n_ = 0;
  double sumE2_ = 0.0, sumXY2_ = 0.0, sumZ2_ = 0.0, sumP2_ = 0.0;
  double maxE_ = 0.0, maxZ_ = 0.0, maxP_ = 0.0;
  double minWallMargin_ = 0.0;
  size_t nOutside_ = 0;

  /** Warped time: the speed ramps from 0 to 1 with a smoothstep over rampDuration */
  double tau(double t) const;
  /** Amplitude (half the diameter) times a smoothstep over rampDuration */
  double amplitude(double t) const;
  /** Pattern of unit amplitude at phase phi, in the horizontal plane before the yaw rotation */
  Eigen::Vector2d unitShape(double phi) const;
  /** Target of the current run at run time t */
  Eigen::Vector3d point(double t) const;
  /** Point of the full-size pattern at phase phi */
  Eigen::Vector3d fullSize(double phi) const;
  /** Target in the current mode, dt after the current time (for the feed-forward differences) */
  Eigen::Vector3d targetAt(double dt) const;
  /** Start a run with the next* settings from the center */
  void startRun();
  /** Blend back to the center; then start a run if startAfter, else hold */
  void returnToCenter(bool startAfter);
  void resetMetrics();
  void rebuildPath();
  double rms(double s) const;
  std::string summary() const;
};
