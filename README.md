# TrajectoryRobogamiController

Robogami arm on the back of a still torso, stirring a pot: the end-effector follows a circle or a figure-eight in a
horizontal plane, at the height it has after stretching out. Built to compare arms of 1 to 4 modules on how
accurately they track the stirring trajectory.

The arm is assembled as in `pbvs_robogami_controller`: `robogami_1` (big) on the torso, `robogami_<n>` (small) at the
end, medium modules in between; closed leg chains as contacts, module stacking as contacts, the leg-distance and
plate limits of `mc_robogami`, and optionally the motor torque limits (`dynamics`).

## Placement

`placement: back` mounts the arm on the torso's `Back` surface, `placement: chest` on `Front` (as
`pbvs_robogami_controller`). `Back` must point away from the body: in `person_description` it is `Front` turned by
180 deg about the vertical (`rpy="3.14159 -1.570796 3.14159"`).

## FSM

1. `TrajectoryRobogami_Initial`
2. `StartPosture` (`TrajectoryRobogamiPosture`): every module to a named posture of `mc_robogami` (`compact`,
   `middle`, `stretched`; default `middle`, top plates halfway in height), full joint vector per module size from
   `<mc_robogami/robogami_postures.h>`. `legTarget` (rad) instead moves only the motors to one angle.
3. `Stir` (`RobogamiStirTrajectory`): the pot center is `potShift` (2 cm) behind the tip of the arm (`endEffector`
   of the last module) once it has settled in `StartPosture`, horizontally along the arm, away from the body; the
   stirring plane is at the tip's height. The tip moves to the pot center smoothly (over `rampDuration`) before the
   first run. `StartPosture` completes
   only when the posture is reached and the arm is still (posture error < 0.001 rad, speed < 1e-4), and warns if it
   completes by its 20 s timeout instead. The pattern starts at the center; its amplitude and speed ramp up over `rampDuration`, so the
   target is smooth. Then `cycles` full-size cycles, then the state holds the last target. Position task on
   `endEffector` with the target's velocity and acceleration as feed-forward; orientation free by default
   (`orientationWeight: 0`).

Transitions are automatic (`StepByStep: false`), so the controller also runs headless.

### Interactive use (mc_rtc GUI, e.g. the mc_rtc panel in RViz)

After the first run (the settings in the yaml), `Stir` keeps running and returns the tip to the pot center. Under
`Stir/Control`:

| Element | Effect |
|---|---|
| `Shape` (circle / eight) | the tip blends back to the center and starts a run of the chosen shape |
| `Period [s]`, `Axis yaw [deg]`, `Cycles` | settings of the next run |
| `Start / restart` | back to the center (if needed) and a new run with the current settings |
| `Return to center` | back to the center and hold |

Every switch is smooth: the running pattern fades into the center over `rampDuration` (position, velocity and
acceleration continuous), and each run ramps up from the center again. Each run has its own metrics (printed at its
end, or as "interrupted" when stopped early; shown under `Stir`). The log marks runs with `Stir_run`, `Stir_shape`
(0 circle, 1 eight) and `Stir_mode` (0 pattern, 1 returning, 2 holding), so runs can be separated offline.

| Setting (`states/Stir`) | Default | |
|---|---|---|
| `shape` | `circle` | `circle`: of the pattern size; `eight`: Gerono lemniscate, as long as the pattern size and half as wide, through the center |
| `potDiameter` | 0.18 m | inner diameter of the pot |
| `potShift` | 0.02 m | pot center behind the tip of the start posture, along the arm (away from the body; negative: towards it) |
| `wallClearance` | 0.02 m | distance kept between the pattern and the wall; the pattern size is `potDiameter - 2 wallClearance` (14 cm) |
| `period` | 6.0 s | per cycle: about 7 cm/s along the pattern (circle 44 cm long; eight 43 cm, 5-10 cm/s along it) |
| `cycles` | 5 | full-size cycles after the ramp |
| `rampDuration` | 2.0 s | |
| `axisYawDeg` | 90 | rotation of the pattern about the vertical. 90: the eight's long axis (14 cm) sideways, across the arm, its 7 cm width along it, the arm's easy direction (in the plane of the tip, the reachable area is much wider sideways than along the arm: e.g. 3 modules about +-160 mm sideways vs -115..+90 mm along the arm). 0: long axis along the arm (back mount) |
| `stiffness`, `weight` | 50, 1000 | position task |

## Output

Log entries (prefix `Stir_`): `target`, `position`, `error`, `errorNorm`, `errorHorizontal`, `errorVertical`,
`pathError` (distance to the nearest point of the full-size pattern, independent of timing), `wallMargin` (pot
radius minus the end-effector's horizontal distance from the pot center; negative: at or beyond the wall), `tiltChangeDeg`
(end-effector tilt change since the start of `Stir`), `phaseCycles`, `measuring` (1 for samples of the full-size
cycles). At the end, the console prints RMS and max of the tracking, path and vertical errors, the smallest wall margin and
the share of time outside the pot, over the full-size cycles; the GUI (`Stir`) shows them live, with the pot wall,
the pattern, the target and the end-effector trace.

## Build

Needs `mc_robogami` with the named postures installed first (it installs `<mc_robogami/robogami_postures.h>`).

```
mkdir -p build && cd build
cmake ../ -DCMAKE_BUILD_TYPE=RelWithDebInfo
make
sudo make install
```

## Run

In `mc_rtc.yaml` (as for `pbvs_robogami_controller`):

```
MainRobot:
  module: [object, "<path>/share/person_description", male_torso]
Enabled: [TrajectoryRobogamiController]
```

Number of modules, placement and pattern: `numModules`, `placement` and `states/Stir` in
`etc/TrajectoryRobogamiController.in.yaml` (installed as `TrajectoryRobogamiController.yaml`), or override them in
`~/.config/mc_rtc/controllers/TrajectoryRobogamiController.yaml`.
