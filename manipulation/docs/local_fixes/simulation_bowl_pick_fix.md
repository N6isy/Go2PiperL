# Simulation bowl pick correction

Date: 2026-09-07

## Initial result

The first complete bowl run failed during `DESCEND`, before the gripper-close
command. The retained log directory is `/tmp/d1_pick_drop.8DSCb5`.

The top-level error was MoveIt execution error `-4`. The controller provided
the useful underlying reason:

```text
State tolerances failed for joint 1: Position Error: 0.046455
State tolerances failed for joint 2: Position Error: 0.014080
GOAL_TOLERANCE_VIOLATED
```

This was not another LIFT-to-CARRY synchronization problem. The arm was
physically prevented from reaching the requested DESCEND endpoint.

## Physical diagnosis

The deterministic scene places the bowl bottom centre at `(0.200, -0.320)` m.
The old fine estimator returned `(0.187, -0.312)` m, an XY error of about
`15 mm`.

Recompiling the exact MuJoCo scene at the commanded endpoint found these
penetrations while the gripper was still open:

- left finger into bowl wall: up to approximately `2.58 mm`;
- right finger into bowl bottom: approximately `3.73 mm`.

MoveIt did not model this as a collision because the target object is removed
from its planning scene during the intentional grasp approach. MuJoCo retained
the real object contact and correctly prevented the arm from reaching the
invalid endpoint.

## Root cause and correction

The design requires a robust fit of the bowl's circular outline, but the
runtime implementation used the binary-mask centroid. A hollow bowl, partial
occlusion and a newly introduced straight mask edge can bias a centroid.

`fit_bowl_circle_on_plane()` now:

1. extracts the largest external mask contour;
2. undistorts and projects it onto the fitted ground plane;
3. uses deterministic RANSAC to find the circular arc while rejecting
   occlusion chords and clipping edges;
4. refines the centre by least squares over the circular inliers.

Only the fine bowl observation uses this circle centre. The coarse observation
retains the mask centroid because it is only used to aim the follow-up camera
view. Joint tolerances, MoveIt start tolerances and global arm gains were not
changed for this bowl correction.

## Verification

- A synthetic circle with its left side occluded verifies that the straight
  chord does not bias the fitted centre; all 14 focused perception tests pass.
- The complete `d1_manipulation` suite passes: 90 tests, 0 failures.
- The corrected fine centre was `(0.196, -0.316)` m, about `6 mm` from the
  deterministic truth instead of about `15 mm`.
- The complete bowl run passed DESCEND, GRASP, LIFT, CARRY, release and STOWED.
  The bowl rose `0.470 m` and was stable inside the bin. Successful log:
  `/tmp/d1_pick_drop.Mj1pRe`.

The controller-manager warning about unavailable FIFO real-time scheduling is
non-fatal in this desktop simulation and was not the cause of the failure.
