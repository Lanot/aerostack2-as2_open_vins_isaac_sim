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

## Files and autopilot selection

| Main estimator | IMU configuration | Measurement axes | Camera calibration |
| --- | --- | --- | --- |
| `estimator_config_px4.yaml` | `kalibr_imu_chain_px4.yaml` | FRD | `kalibr_imucam_chain_px4.yaml` |
| `estimator_config_ardupilot.yaml` | `kalibr_imu_chain_ardupilot.yaml` | FLU | `kalibr_imucam_chain_ardupilot.yaml` |

Both profiles use the same IMU topic; the selected autopilot determines its axes:

- PX4: `bridge/fmu/out/imu`, converted from `fmu/out/vehicle_imu`.
- ArduPilot/MAVROS: `bridge/fmu/out/imu`, relayed from `mavros/imu/data_raw`.

Both bridge outputs are `sensor_msgs/msg/Imu`. The old shared stereo
`kalibr_imu_chain.yaml` is replaced by the two files above. Custom main configs
that referenced that stereo file should select the matching new IMU chain.
The mono configuration directory has its own IMU chain and is unaffected.
Your aerostack2.yaml publishes this shared output topic. Select the
profile by the actual measurement axes, not just a topic or frame_id string.
The identity T_i_b does not rotate the messages. Axis differences are encoded in
T_imu_cam. The metadata update_rate=200 does not command or resample the bridge;
OpenVINS propagates using IMU header timestamps. Check the actual simulation-time
rate. The preserved Pegasus noise values are a starting model; autopilot filtering
and integration can alter the effective noise.

Only one selected autopilot and its matching estimator profile should be running
for this vehicle. The two profiles do not require two estimators simultaneously.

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

## Apply and build

The topic update restores `bridge/fmu/out/imu` for both autopilots.
Their separate IMU configuration files and estimator references are retained. Camera calibration, timing offsets,
initialization parameters and nominal noise values are preserved.
The existing setup.py glob installs all six stereo YAML files.

```bash
cd /home/tolik/workspaces/aerostack2_ws/src/as2_open_vins_isaac_sim
git apply --check ~/Downloads/openvins-shared-imu-topic.patch
git apply ~/Downloads/openvins-shared-imu-topic.patch

cd /home/tolik/workspaces/aerostack2_ws
colcon build --packages-select as2_open_vins_isaac_sim --symlink-install
source install/setup.bash
```

## Run PX4

```bash
ros2 launch as2_open_vins_isaac_sim openvins.launch.py \
  namespace:=drone0 use_sim_time:=true \
  config_path:=/home/tolik/workspaces/aerostack2_ws/src/as2_open_vins_isaac_sim/config/quad-iris/stereo/estimator_config_px4.yaml
```

## Run ArduPilot/MAVROS

```bash
ros2 launch as2_open_vins_isaac_sim openvins.launch.py \
  namespace:=drone0 use_sim_time:=true \
  config_path:=/home/tolik/workspaces/aerostack2_ws/src/as2_open_vins_isaac_sim/config/quad-iris/stereo/estimator_config_ardupilot.yaml
```

Append `rviz:=true` if desired. RViz display topic names can still refer to the old
monocular camera; choose the new left/right image topics manually. Configuring
RViz is separate from estimator subscriptions and was not changed here.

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
  --namespace drone0 --camera stereo_camera_nadir --mode stereo --baseline 0.10
```

Left/right images must have compatible QoS with the subscribers and matching
acquisition timestamps. Both header stamp timelines must agree with IMU and /clock;
zero timeshift assumes the simulator's shared acquisition timeline is preserved.
Do not tune extrinsic or time offset online to compensate for an incorrect bridge.

## Validation performed

- All six stereo YAML files opened with OpenCV FileStorage.
- Each estimator references its own IMU chain and subscribes to the shared
  topic declared in aerostack2.yaml; all topic names remain relative.
- Numerical estimator parameters, nominal noise, IMU calibration, time offsets
  and camera calibration match the previous files.
- The setup.py stereo glob includes both new IMU chains.
- Documentation links and clean patch application were checked.
- Live DDS reception and VIO performance were not tested for this topic update.
