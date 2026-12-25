# Go2–D1 coordinate setup record (2026-09-09)

## Scope and safety status

This record configures the stationary rigid relationship between the Go2 body,
the D1095 base, and its wrist camera. No control stack or motion command was
started while applying the configuration.

The Go2-to-D1 value is a **provisional tutorial-mount value**, accepted by the
user because the physical installation follows the repository tutorial. It is
not promoted to a measured calibration until it passes the stationary RViz/TF
checks below.

## Observed hardware

- Go2 host: `lzq@192.168.123.18`
- D1 control network interface on Go2: `eth0`
- Arm profile: `D1095`
- Wrist D435i ASIC serial: `233622079350`
- Two D435i devices are enumerated at USB paths `1-2` and `1-3`.
- Both devices currently negotiate at 480 Mbit/s on Bus 01. Use
  `640x480@6 Hz` for the wrist stream while both cameras share this bus.

## Configured rigid transforms

The runtime already publishes the following transforms:

```text
go2_base --T_G_A--> base_link --robot joints--> Link6 --T_L_W--> wrist_camera_link
```

The provisional Go2-to-arm mounting transform is:

```yaml
translation_xyz_m: [0.0, 0.0, 0.057961769402]
quaternion_xyzw: [0.0, 0.0, 0.0, 1.0]
```

It means that a point expressed in the D1 `base_link` frame is mapped into the
Go2 `go2_base` frame by:

```text
p_G = T_G_A p_A
```

Therefore a Go2-frame target is mapped into the arm frame by the inverse:

```text
p_A = inverse(T_G_A) p_G
```

For the identity rotation and +0.057961769402 m Z offset used here, this is:

```text
x_A = x_G
y_A = y_G
z_A = z_G - 0.057961769402
```

Application code must not hard-code those equations. It sends a
`geometry_msgs/PointStamped` with the original frame and timestamp. tf2 applies
the configured transform, including future rotation corrections.

## Front-camera path

The current integration camera model converts D435i optical coordinates
`(+X right, +Y down, +Z forward)` to Go2 body coordinates
`(+X forward, +Y left, +Z up)`. With camera pitch `theta` and optical point
`(x_c, y_c, z_c)`:

```text
x_G = x_offset + z_c cos(theta) - y_c sin(theta)
y_G = y_offset - x_c
z_G = z_offset - z_c sin(theta) - y_c cos(theta)
```

The repository's current provisional front-camera values are:

```text
x_offset = 0.179 m
y_offset = -0.009 m
z_offset = 0.420 m
theta    = 25 degrees downward
```

The resulting target must be labelled `frame_id: go2_base`. The manipulation
Action then transforms it to `base_link` through tf2. If a ROS front-camera
driver later publishes a fully calibrated optical-frame TF, retain that
optical `frame_id` instead and remove the manual optical-to-body conversion;
the two approaches must not be applied simultaneously.

## Stationary acceptance checks

After the ARM64 runtime is built, start TF/camera visualization without issuing
a pick or drop command, then check:

```bash
ros2 run tf2_ros tf2_echo go2_base base_link
ros2 run tf2_ros tf2_echo base_link wrist_camera_color_optical_frame
```

Expected first-transform translation is approximately `(0, 0, 0.057962)` with
zero roll/pitch/yaw. In RViz, the D1 pedestal must sit on the real Go2 mounting
surface and the wrist-camera axes must move rigidly with Link6.

Next, place a stationary object with a measured Go2-frame position. Publish or
display its `PointStamped` marker and confirm that it lands on the same object
in both the front RGB-D view and the arm planning scene. Do not enable grasping
until this check passes.

## Rollback

The machine-local YAML is independent of tracked source. To roll back, restore
the previous `real_machine.local.yaml` backup (if present) or remove the local
overlay and regenerate it with `deploy/configure_d1_manipulation.sh`. Never
replace the measured wrist hand-eye transform merely to compensate for an
incorrect Go2-to-arm mount transform.

## 2026-09-09 ARM64 legacy-builder correction

The first Go2 runtime build completed the shared ARM64 dependencies but then
failed at Dockerfile stage `amd64` with:

```text
RUN test "${TARGETARCH}" = amd64
returned a non-zero code: 1
```

The install script did pass `--target arm64`. The Go2 Docker daemon uses the
legacy builder, which nevertheless executes all Dockerfile stages textually
preceding the requested target, including unrelated sibling stages. The
Dockerfile now places the dependency-free `arm64` target before `amd64`. The
ARM64 target therefore stops before amd64-only packages; an amd64 build can
still continue through its own guarded target. No robot-control setting or
motion parameter was changed by this correction.

The USB topology was also rechecked after replacing the wrist-camera cable.
Both D435i devices remained on Bus 01 at `480M`; Bus 02 supports `10000M` but
had no child device. The cable replacement alone therefore did not establish
a USB 3 link. Low-rate checkerboard calibration may continue at
`640x480@6 Hz`, but dual high-rate RGB-D operation is not accepted until
`lsusb -t` reports the relevant camera at `5000M` or faster.

## 2026-09-10 front-camera to arm-base candidate calibration

The 12-by-9-square, 6 mm checkerboard was observed jointly by the Go2 front
D435I (`243222071711`) and the D1 wrist D435I (`233622079350`). Seven accepted
views produced a stereo RMS of `0.280898 px`. The progressive solutions from
three through seven views stayed within `0.965 mm / 0.081 deg` of the final
solution. A later eighth, single planar-PnP check differed by
`24.45 mm / 3.85 deg`, so it was retained as a diagnostic outlier and was not
allowed to replace the multi-view result.

The stereo result was composed with read-only D1095 joint feedback, the URDF
forward kinematics, the configured Link6 hand-eye transform, and the RealSense
factory camera-link-to-color-optical transforms. The resulting direct mapping
is:

```text
p_base_link = R_base_from_front_optical p_front_optical + t
t = [0.370414675064, 0.041029925017, 0.058305784725] m
q_xyzw = [0.571961766127, -0.534957515540,
          0.456133347395, -0.422637627349]
```

The complete matrix, intrinsics, serial numbers, quality data, convention, and
provenance are stored in
`integration/calibration/go2_front_to_d1_base_20260910.yaml`. The read-only
converter is `integration/front_camera_to_arm_base.py`. The old
`integration.camera_mount.CameraMount` remains unchanged because it is a
navigation-oriented four-parameter approximation in the Go2 body frame, not
the six-degree-of-freedom arm calibration.

Views 1-7 were originally stored only in `/tmp` and disappeared after reboot
or cleanup. This is a traceability defect even though the numerical solution
was already recorded. The result is therefore a candidate until 3-5 known
workspace points pass the RViz static check documented in
`integration/calibration/README.md`. No motion command may use this transform
before that check.

### 2026-09-10 traceable recalibration superseding the candidate

The failed candidate was not released for motion. Seven new accepted views
were captured to
`integration/calibration/captures/20260910_dual_d435_recalibration/`, including
source images, per-capture metadata, rejected attempts, and SHA-256 hashes.
The new joint stereo solution has RMS `0.244704 px` and baseline
`0.446664 m`. The six-to-seven-view change is `0.180 mm / 0.0595 deg`.
Checkerboard-centre consistency across the seven views is `7.98 mm` mean and
`9.71 mm` maximum.

Read-only D1095 feedback after capture remained approximately
`[0.9, -90.9, 86.5, 6.9, 15.0, -2.8, 60.4] deg`, matching the start pose; the
feedback also reported disabled power/enable state. Composing the new stereo
result with the unchanged URDF, wrist hand-eye, and RealSense internal TF gives:

```text
t_base_from_front_optical = [0.365216404321, 0.037316066345,
                             0.045620331537] m
q_xyzw = [0.578746792039, -0.543871270230,
          0.446969109236, -0.411673180462]
```

The YAML initially advanced to `accepted_for_static_rviz_validation`. This
superseded the earlier numbers in the preceding section without authorizing
automatic motion; the later operator decision is recorded below.

### Static RViz review and coarse-handoff acceptance

The static RViz session intentionally launched only `robot_state_publisher`, a
static validation publisher, RViz, and TF listeners on isolated ROS domain 79.
No controller, MoveIt executor, action server, or D1 command publisher was
started. The saved pose-07 front and wrist chains appeared as separate marker
centres `9.71 mm` apart (`1.76, 2.45, 9.23 mm` by base-frame axis), matching the
numerical result. The operator accepted this accuracy for coarse front-camera
handoff followed by wrist-camera refinement.

A yellow-cube RGB-D follow-up correctly segmented the cube in both cameras,
but the median yellow pixels belonged to different visible cube faces. Their
69 mm separation is therefore not a corresponding-point extrinsic error and
was marked inconclusive rather than used to alter the calibration. The images,
measurements, and decision are in
`integration/calibration/validation/yellow_cube_20260910/`.

`real_system.launch.py` now optionally publishes the direct static transform
when `site.front_camera_optical_in_arm_base.enabled` is true. The checked-in
generic config keeps it disabled; the developer and Go2 site-local overlays
contain the measured transform. The Go2 source configuration and launch file
were backed up before synchronization. An isolated ARM64 `d1_bringup` build
completed successfully. The active transform is restricted to coarse target
seeding and must not be used for front-camera-only open-loop precision grasping.
