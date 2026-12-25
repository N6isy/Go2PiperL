# Simulation zucchini loaded-LIFT servo correction

Date: 2026-09-07

## Symptom

The visual zucchini pipeline completed four bounded `FINETUNE_GRASP`
observations, descended, and closed the gripper. Its Cartesian LIFT trajectory
then ended with MoveIt error `-4`.

The underlying controller diagnostic in
`/tmp/d1_pick_drop.DJ6ooX/stack.log` was:

```text
State tolerances failed for joint 1
Position Error: -0.015508, Position Tolerance: 0.008000
GOAL_TOLERANCE_VIOLATED: goal_time_tolerance exceeded by 2.006942 seconds
```

This differs from the earlier cube LIFT-to-CARRY start-state rejection. Here,
the LIFT trajectory itself was aborted because Joint1 did not reach its final
goal under load.

## Root cause

The deterministic simulation config assigns `0.08 kg` to the cube and
`0.18 kg` to the zucchini. The MuJoCo arm actuators are proportional-derivative
position servos. With `arm_kp=50`, loaded Joint1 reached a static equilibrium
about `0.0155 rad` away from the requested endpoint. Increasing only
`goal_time` would not correct this steady-state load error.

## Change

In `simulation/d1_mujoco_sim/config/sim.yaml`:

```text
arm_kp: 50.0 -> 120.0
arm_kv:  5.0 ->   8.0
```

The proportional stiffness increase gives the loaded joint enough endpoint
authority to satisfy the existing `0.008 rad` ros2_control goal tolerance. The
velocity feedback increase adds damping for the stiffer servo. Neither the
controller goal tolerance nor MoveIt's `0.01 rad` start tolerance is relaxed.

These are simulation-only dynamics parameters; they do not change D1 physical
hardware gains or authorize a real-arm motion.

## Regression protection and validation

`simulation/d1_mujoco_sim/tests/test_model.py` now checks that all six arm
actuators receive the configured `120.0` position gain and `-8.0` velocity
bias coefficient in the compiled MuJoCo model.

Run:

```zsh
python -m pytest simulation/d1_mujoco_sim/tests
./tools/validation/scripts/accept_cube_pick_drop.zsh --object zucchini --headless
./tools/validation/scripts/accept_cube_pick_drop.zsh --object cube --headless
```

The zucchini run must pass LIFT, CARRY, release and STOWED. The cube run checks
that the stiffer simulation servo did not regress the established task.

## Verification record

Verification performed on 2026-09-07:

- All 45 `simulation/d1_mujoco_sim/tests` tests passed.
- The complete zucchini pick/drop acceptance passed. The zucchini rose
  `0.474 m`, reached CARRY, was released stably inside the bin, and the arm
  returned to STOWED. Log directory: `/tmp/d1_pick_drop.Fa6iZx`.
- The complete cube regression also passed. The cube rose `0.466 m`, was
  released stably inside the bin, and the arm returned to STOWED. Log
  directory: `/tmp/d1_pick_drop.pOHUto`.
- Neither run reported `GOAL_TOLERANCE_VIOLATED` or MoveIt error `-4`.
