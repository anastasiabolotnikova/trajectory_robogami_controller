#include "TrajectoryRobogami_Initial.h"

bool TrajectoryRobogami_Initial::run(mc_control::fsm::Controller &)
{
  output("OK");
  return true;
}

EXPORT_SINGLE_STATE("TrajectoryRobogami_Initial", TrajectoryRobogami_Initial)
