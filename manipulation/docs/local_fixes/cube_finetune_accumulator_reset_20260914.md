# Cube FINETUNE adaptive-sampling accumulator reset (2026-09-14)

## Symptom

During a real yellow-cube pick, individual FINETUNE estimates were nearly
identical, but the full stability check reported 13--40 mm standard deviation
and aborted the pick.

## Root cause

Adaptive sampling first acquired one quick sample and then reused the same
`FineTuneMeasurement` object for the full three-frame confirmation. The
measurement routine accumulated into the existing output vectors without
resetting them. It therefore divided four samples' sum by three, and a retry
accumulated the already-invalid result again.

This explains the recorded progression: stable per-frame planning centres near
`(-0.059, -0.281, -0.111)` m produced a false finger coordinate near 120 mm,
then 130.3 mm on retry.

## Fix

`YellowCubePickStrategy::measureFineTune()` now resets its output value at the
start of every acquisition set. Each quick sample, full confirmation, and retry
is therefore statistically independent.

No calibrated prism bounds, 2 mm stability limit, collision check, or motion
limit was relaxed.

The integration gateway also treats ROS `RCLError` during externally requested
shutdown as a normal cleanup path, removing a misleading traceback after the
supervisor has already stopped the local gateway.

## Verification contract

- A source-level regression assertion requires the reset.
- Unit tests and shell syntax checks must pass before deployment.
- Real verification begins only after the operator confirms Go2 is lying, D1
  is `READY_STOWED`, the gripper is empty, the workspace is clear, and the
  emergency stop is available.
