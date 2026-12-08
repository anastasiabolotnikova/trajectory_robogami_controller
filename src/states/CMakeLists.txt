# State names are prefixed so that they do not clash with the states of pbvs_robogami_controller, which are
# installed in the same state library folder.
add_fsm_state_simple(TrajectoryRobogami_Initial)
add_fsm_state_simple(TrajectoryRobogamiPosture)
add_fsm_state_simple(RobogamiStirTrajectory)
