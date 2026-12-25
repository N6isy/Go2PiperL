# Simulation joint goal tolerance correction

Date: 2026-09-07

## Symptom

The deterministic yellow-cube pick reached `LIFT`, but the cached loaded
`LIFT -> CARRY` plan was rejected before CARRY motion began. The task manager
entered `FAULTED` with `PICK_EXECUTION_ERROR`, and MoveIt reported error code
`-4`.

The decisive MoveIt diagnostic was:

```text
Invalid Trajectory: start point deviates from current robot state more than 0.01
joint 'Joint1': expected: 1.11017, current: 1.12575
```

The observed Joint1 difference was about `0.01558 rad` (`0.89 deg`).

## Root cause

The simulation `joint_trajectory_controller` previously accepted a per-joint
goal error of `0.04 rad`, while MoveIt required the next trajectory to begin
within `0.01 rad` of its planned start. A LIFT segment could therefore report
success under the controller contract and still be rejected immediately by
MoveIt's stricter start-state validation.

## Change

In `src/d1_ros2_control/config/controllers.yaml`, the Joint0--Joint5 goal
tolerances were changed from `0.04 rad` to `0.008 rad`.

The new relationship is intentionally strict:

```text
controller joint goal tolerance = 0.008 rad
MoveIt allowed start tolerance  = 0.010 rad
```

This preserves a `0.002 rad` margin. MoveIt's safety check was not relaxed.
The trajectory/path tolerance remains `0.15 rad`, and `goal_time` remains
`2.0 s`.

This setting governs the standard simulation `joint_trajectory_controller`.
The physical backend uses the explicit D1 joint-segment controller and retains
its separate feedback and completion checks.

## Regression protection

`test_controller_tolerance_contract.py` reads both controller and MoveIt YAML
files and requires every Joint0--Joint5 goal tolerance to be positive and
strictly smaller than MoveIt's `allowed_start_tolerance`.

Run the focused verification with:

```zsh
colcon build --symlink-install \
  --packages-select d1_ros2_control d1_moveit_config d1_manipulation \
  --cmake-args -DD1_BUILD_COMMISSIONING_TOOLS=ON
colcon test --packages-select d1_ros2_control
colcon test-result --verbose
```

Then validate the failing boundary and the complete task:

```zsh
./tools/validation/scripts/accept_visual_cube_grasp.zsh --headless --stage carry
./tools/validation/scripts/accept_cube_pick_drop.zsh --headless
```

Acceptance requires `PICK STAGE SUCCEEDED`, `DROP SUCCEEDED`, and the final
`ACCEPTANCE PASSED` line. If CARRY still fails, retain the generated
`/tmp/d1_visual_cube.*` or `/tmp/d1_pick_drop.*` logs; the next investigation
should add an explicit fresh-feedback synchronization at the LIFT/CARRY
boundary rather than increasing MoveIt's start tolerance.

## Verification record

Verification performed on 2026-09-07 after rebuilding the affected packages:

- `d1_ros2_control` and `d1_manipulation`: 89 tests, 0 errors, 0 failures.
- Focused visual-cube CARRY acceptance: passed. The cube rose `0.466 m`, the
  task reached `VERIFY_GRASP`, and the retained log directory was
  `/tmp/d1_visual_cube.y8JymS`.
- Full pick/drop acceptance: passed on a fresh scene. The cube was picked,
  carried, released stably inside the bin, and the arm returned to STOWED. The
  retained log directory was `/tmp/d1_pick_drop.0otGn0`.

One earlier full-flow attempt stopped during `FINETUNE_GRASP` because the cube
remained outside the calibrated safe prism. It did not reach LIFT/CARRY and did
not reproduce MoveIt error `-4`; its log directory was
`/tmp/d1_pick_drop.dQmtew`. A fresh-scene rerun completed the full flow, so this
was recorded as a separate perception/calibration retry rather than attributed
to the controller-tolerance change.
