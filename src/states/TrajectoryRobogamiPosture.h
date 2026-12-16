#pragma once

#include <mc_control/CompletionCriteria.h>
#include <mc_control/fsm/State.h>
#include <mc_tasks/PostureTask.h>

/** Drives every module to a named posture of mc_robogami (<mc_robogami/robogami_postures.h>): "compact", "mid-compact",
 * "middle", "mid-stretched" or "stretched", the full joint vector of the module's size (motors and the passive joints of the leg chains). With
 * legTarget set instead, only the three motors go to that angle. The posture tasks get a higher stiffness while the
 * state runs, so that the arm settles quickly. Completes when the posture tasks meet the completion criteria (warns
 * if they complete by timeout, i.e. the posture was not reached). */
struct TrajectoryRobogamiPosture : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  std::string posture_ = "middle";
  bool useLegTarget_ = false;
  double legTarget_ = 1.0;
  double stiffness_ = 5.0; // posture task stiffness while settling (restored at teardown)
  std::vector<double> savedStiffness_;
  mc_rtc::Configuration completionConfig_;

  std::vector<std::shared_ptr<mc_tasks::PostureTask>> postureTasks_;
  std::vector<mc_control::CompletionCriteria> completion_;
};
