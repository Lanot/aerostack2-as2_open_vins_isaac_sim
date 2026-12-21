# OpenVINS stereo profiles for stereo_camera_nadir

Prepared from the current declaration in
`project_pegasus_isaac_sim/config/custom_world.yaml`:

- Mount in body FLU: position `[0.30, 0.05, -0.025]` m, intrinsic ZYX
  `[yaw, pitch, roll] = [0, 90, 0]` degrees.
- Two parallel cameras, 0.10 m baseline, 640x480 at 25 Hz.
- cam0 = left; cam1 = right; no rig IMU or renderer depth stream is required.
- Rendered ideal pinhole K: `[417.0321193091858, 399.4270757641243, 320, 240]`.
  These are the current rig code defaults, not the old monocular 457 px focal length.
  The actual CameraInfo K should agree. Do not replace raw K with rectified P.

## PX4 odometry and calibration

The PX4 estimator uses `estimator_config_px4.yaml`, `kalibr_imu_chain.yaml` and
`kalibr_imucam_chain_px4.yaml`. The IMU bridge publishes PX4 body FRD samples
on `bridge/fmu/out/imu`. Its `update_rate` setting is descriptive. OpenVINS
uses the message timestamps. For MAVROS FLU data, use a separate estimator
configuration referencing `kalibr_imucam_chain_ardupilot.yaml` instead.

For normal odometry the camera mounts and intrinsics stay fixed. The shared
camera-to-IMU time offset starts at zero and can adapt to the PX4 sample clock.
The 30 Hz tracker limit leaves room for rounding of the 25 Hz camera stamps.
Run `calib_ov.sh` separately to estimate the mounts as well. Keep exported
candidate fragments separate until checked against the rig and another flight.

## Topics and extrinsics

With `namespace:=drone0`, OpenVINS subscribes to:

- `/drone0/stereo_camera_nadir/left/image_raw`
- `/drone0/stereo_camera_nadir/right/image_raw`
- IMU for either selected autopilot: `/drone0/bridge/fmu/out/imu`

Do not put a leading slash or duplicate /drone0 in the relative YAML topic names.
The exported T_imu_cam maps optical camera coordinates (right/down/forward) to the
chosen IMU measurement frame. The IMU origin is assumed to coincide with the
simulated body origin. Do not bake the drone's spawn yaw/position or ENU/NED world
rotation into this fixed sensor mounting transform.

The physical camera centers are:

| Frame | cam0 left position (m) | cam1 right position (m) |
| --- | --- | --- |
| Body FLU / MAVROS IMU | `[0.30, 0.10, -0.025]` | `[0.30, 0.00, -0.025]` |
| Body FRD / PX4 IMU | `[0.30, -0.10, 0.025]` | `[0.30, 0.00, 0.025]` |

Both cameras use this camera-to-IMU rotation for PX4:

```text
[[0, -1, 0],
 [1,  0, 0],
 [0,  0, 1]]
```

For ArduPilot/MAVROS:

```text
[[ 0, -1,  0],
 [-1,  0,  0],
 [ 0,  0, -1]]
```

The new rig implementation already used correct quaternion ordering; these
profiles match its +90-degree nadir mount, independently of the legacy monocular
camera fix. Do not reuse the old mono extrinsics or their image-roll workaround.

## Run PX4

From a sourced Aerostack2 workspace with Isaac Sim and the PX4 bridge running,
start only one estimator.

```bash
./src/as2_open_vins_isaac_sim/test_ov.sh
```

The script prints a fresh directory under `/tmp/ov-test.*` containing
`ov_est.txt` and `ov_std.txt`. In the estimate log, columns 6–8 are the
OpenVINS position in metres and column 18 is the time offset in seconds
(counting from one). For a vertical climb followed by a hover, compare the
change in column 8 with the change in altitude over the same interval.
Inspect `/drone0/trackhist` for loss of features if the position runs away.

The launch transform from `drone0/map` to `global` uses 210° for the current
`custom_world.yaml` setup. OpenVINS initializes without an absolute heading.
Check the alignment against horizontal motion each run. Override it with
`test_ov.sh global_yaw:=<radians>` if needed. This rotation affects the RViz
overlay only and cannot fix altitude drift.

## Startup and runtime checks

The existing policy is preserved: `init_dyn_use: true`, `init_dyn_min_deg: 10`,
`try_zupt: false`, `zupt_only_at_beginning: false`. Stereo provides instantaneous
metric baseline constraints, but does not bypass OpenVINS' dynamic initialization
motion/feature gates. Use textured views and sufficient rotation/translation
within the initialization window. Hovering with little rotation can still fail
that gate. Images turning black or losing texture at landing still prevent visual
updates; stereo alone does not solve sensor occlusion or ground intersection.

```bash
# Check the shared IMU topic for the selected autopilot.
ros2 topic hz /drone0/bridge/fmu/out/imu --use-sim-time
ros2 topic echo /drone0/stereo_camera_nadir/left/camera_info --once
ros2 topic echo /drone0/stereo_camera_nadir/right/camera_info --once
ros2 topic info -v /drone0/stereo_camera_nadir/left/image_raw
ros2 topic info -v /drone0/stereo_camera_nadir/right/image_raw

ros2 run project_pegasus_isaac_sim check_camera_rig.py \
  --namespace drone0 --camera stereo_camera_nadir --mode quad-iris-stereo --baseline 0.10
```

Left/right images must have compatible QoS with the subscribers and matching
acquisition timestamps. Both header stamp timelines must agree with IMU and /clock;
zero timeshift assumes the simulator's shared acquisition timeline is preserved.
Do not tune extrinsic or time offset online to compensate for an incorrect bridge.
