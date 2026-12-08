#include "TrajectoryRobogamiPosture.h"

#include "../TrajectoryRobogamiController.h"

#include <mc_robogami/robogami_postures.h>

void TrajectoryRobogamiPosture::configure(const mc_rtc::Configuration & config)
{
  config("posture", posture_);
  config("stiffness", stiffness_);
  if(config.has("legTarget"))
  {
    useLegTarget_ = true;
    legTarget_ = config("legTarget");
  }
  if(config.has("completion")) { completionConfig_ = config("completion"); }
}

void TrajectoryRobogamiPosture::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<TrajectoryRobogamiController &>(ctl_);
  for(const auto & name : ctl.moduleNames())
  {
    auto postureTask = ctl.getPostureTask(name);
    if(useLegTarget_)
    {
      postureTask->target({{"l1", {legTarget_}}, {"l2", {legTarget_}}, {"l3", {legTarget_}}});
      mc_rtc::log::info("[{}] {}: motors to {:.3f} rad", this->name(), name, legTarget_);
    }
    else
    {
      const auto & variant = ctl.robots().robot(name).module().name;
      const auto & p = mc_robogami::posture(variant, posture_);
      postureTask->target(p.joints);
      mc_rtc::log::info("[{}] {} ({}): posture {}, motors at {:.3f} rad, top plate at {:.1f} mm", this->name(), name,
                        variant, posture_, p.motorAngle, 1000.0 * p.topHeight);
    }
    savedStiffness_.push_back(postureTask->stiffness());
    postureTask->stiffness(stiffness_);
    postureTasks_.push_back(postureTask);
    completion_.emplace_back();
    completion_.back().configure(*postureTask, ctl.solver().dt(), completionConfig_);
  }
}

bool TrajectoryRobogamiPosture::run(mc_control::fsm::Controller &)
{
  for(size_t i = 0; i < postureTasks_.size(); ++i)
  {
    if(!completion_[i].completed(*postureTasks_[i])) { return false; }
  }
  for(size_t i = 0; i < postureTasks_.size(); ++i)
  {
    if(completion_[i].output().find("timeout") != std::string::npos)
    {
      mc_rtc::log::warning("[{}] {} completed by timeout: posture not reached (error {:.4f})", name(),
                           postureTasks_[i]->name(), postureTasks_[i]->eval().norm());
    }
  }
  output("OK");
  return true;
}

void TrajectoryRobogamiPosture::teardown(mc_control::fsm::Controller &)
{
  for(size_t i = 0; i < postureTasks_.size(); ++i) { postureTasks_[i]->stiffness(savedStiffness_[i]); }
}

EXPORT_SINGLE_STATE("TrajectoryRobogamiPosture", TrajectoryRobogamiPosture)
