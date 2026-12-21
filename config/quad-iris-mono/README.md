# Mono OpenVINS profiles: PX4 FRD and ArduPilot/MAVROS FLU

## Camera and frame assumptions

These profiles describe the standalone `camera_nadir` declared in
`project_pegasus_isaac_sim/config/world.yaml`:

```yaml
model_type: camera
model_name: camera_nadir
config:
  position: [0.30, 0.05, -0.025]
  orientation: [0.0, 90.0, 0.0]
  frequency: 25
  resolution: [640, 480]
```

Position is in the simulated body FLU frame. Angles are intrinsic ZYX
`[yaw, pitch, roll]` degrees. The camera looks down after the Pegasus
MonocularCamera quaternion-order fix: SciPy xyzw is converted to Isaac wxyz and
`camera_axes="world"` is used. The simulated IMU origin is assumed to coincide
with the body origin.

The current `custom_world.yaml` declares `stereo_camera_nadir`, not the
standalone `camera_nadir`. Use a world that instantiates the camera above and
provides textured views. The default `world.yaml` selects an empty scene, which
is useful for checking streams but does not guarantee useful visual features.
This config patch does not change or select the simulator world.

## Files and autopilot selection

| Main estimator file | IMU measurement axes | Camera calibration file |
| --- | --- | --- |
| `estimator_config_px4.yaml` | FRD: forward, right, down | `kalibr_imucam_chain_px4.yaml` |
| `estimator_config_ardupilot.yaml` | FLU: forward, left, up | `kalibr_imucam_chain_ardupilot.yaml` |

Both reference `kalibr_imu_chain.yaml` and subscribe to the relative topic
`bridge/fmu/out/imu`. The current Pegasus bridge converts PX4 VehicleImu
integration deltas to sensor_msgs/Imu rates without changing FRD axes. For
ArduPilot it relays the sensor_msgs/Imu samples already converted to FLU by
MAVROS. Running a different bridge can change these assumptions.

A shared topic does not imply shared measurement axes. Select the matching
profile before starting OpenVINS. Renaming a topic or changing frame_id does
not rotate its vectors. Both autopilots use FRD internally; the FLU convention
here is supplied by MAVROS.

The folder follows the stereo naming pattern: two estimator files, two camera
chains, one shared IMU chain, and this README. The old generic
`estimator_config_px4.yaml` and `kalibr_imucam_chain.yaml` are replaced by the explicit
per-autopilot files. The package's existing setup.py mono glob installs all five
YAML files; no setup.py or launch implementation change is required.

## Corrected camera-to-IMU extrinsics

`T_imu_cam` maps optical camera coordinates (right, down, forward) into the IMU
measurement frame:

```text
p_imu = R_camera_to_imu * p_camera + position_camera_in_imu
```

For PX4 FRD:

```yaml
T_imu_cam:
  - [0.0, -1.0, 0.0,  0.30]
  - [1.0,  0.0, 0.0, -0.05]
  - [0.0,  0.0, 1.0,  0.025]
  - [0.0,  0.0, 0.0,  1.0]
```

For ArduPilot/MAVROS FLU:

```yaml
T_imu_cam:
  - [ 0.0, -1.0,  0.0,  0.30]
  - [-1.0,  0.0,  0.0,  0.05]
  - [ 0.0,  0.0, -1.0, -0.025]
  - [ 0.0,  0.0,  0.0,  1.0]
```

Both rotation and translation are converted between FLU and FRD using
`diag(1, -1, -1)`. The old mono matrix contained the pre-fix camera rotation:
its FRD rotation differs from the current corrected mount by 180 degrees about
the optical viewing axis. Reusing it after the camera fix creates an additional
extrinsic error beyond the IMU frame mismatch. These files account for both.

The standalone mono camera has no stereo half-baseline displacement: its body
FLU position is `[0.30, 0.05, -0.025]`, whereas the current stereo left camera is
at `[0.30, 0.10, -0.025]`. Do not copy the stereo left-camera translation into
this mono calibration.

The preserved intrinsics are approximately
`[fx, fy, cx, cy] = [457.00735, 457.00735, 320, 240]`, matching the monocular
camera's 70-degree horizontal pinhole FOV at 640x480 and the earlier CameraInfo.
Distortion is zero. The stereo rig has different intrinsics; changing only the
image topic to a stereo left stream would not make this profile match that view.
Recompute the calibration if camera mounting, resolution, intrinsics or IMU origin
changes. The drone's spawn pose is not part of these fixed extrinsics.

## Preserved estimator policy

- Mono mode: `use_stereo: false`, `max_cameras: 1`.
- Dynamic initialization: `init_dyn_use: true`, `init_dyn_min_deg: 10`.
- No zero-velocity updates: `try_zupt: false`, `zupt_only_at_beginning: false`.
- Camera calibration and time-offset estimation remain disabled.
- Noise values, feature limits and update thresholds are preserved.
- `track_frequency` is set to 25 Hz to match the camera rather than the previous
  30 Hz cap. IMU `update_rate: 200` is retained as metadata; OpenVINS computes
  integration intervals from message header timestamps.

Dynamic initialization still needs sufficient visual tracks and IMU excitation
within its initialization window. A nearly motionless hover can fail the
rotation gate. Correct calibration does not recover lost image features when a
nadir camera becomes occluded or produces black frames on landing.

## Apply and build

```bash
cd /home/tolik/workspaces/aerostack2_ws/src/as2_open_vins_isaac_sim
git apply --check ~/Downloads/openvins-quad-iris-mono-autopilot-profiles.patch
git apply ~/Downloads/openvins-quad-iris-mono-autopilot-profiles.patch

cd /home/tolik/workspaces/aerostack2_ws
colcon build --packages-select as2_open_vins_isaac_sim --symlink-install
source install/setup.bash
```

## Run

The existing launch default and test_ov.sh still select stereo. Select the mono
configuration explicitly. For PX4:

```bash
ros2 launch as2_open_vins_isaac_sim openvins.launch.py \
  namespace:=drone0 use_sim_time:=true \
  config_path:=/home/tolik/workspaces/aerostack2_ws/src/as2_open_vins_isaac_sim/config/quad-iris/quad-iris-mono/estimator_config_px4.yaml
```

For ArduPilot/MAVROS:

```bash
ros2 launch as2_open_vins_isaac_sim openvins.launch.py \
  namespace:=drone0 use_sim_time:=true \
  config_path:=/home/tolik/workspaces/aerostack2_ws/src/as2_open_vins_isaac_sim/config/quad-iris/quad-iris-mono/estimator_config_ardupilot.yaml
```

Append `rviz:=true` if desired. The namespace resolves input topics to
`/drone0/camera_nadir/color/image_raw` and `/drone0/bridge/fmu/out/imu`.

## Runtime checks

```bash
ros2 topic echo /drone0/camera_nadir/color/camera_info --once
ros2 topic info -v /drone0/camera_nadir/color/image_raw
ros2 topic echo /drone0/bridge/fmu/out/imu --once \
  --qos-reliability best_effort
ros2 topic hz /drone0/bridge/fmu/out/imu --use-sim-time
ros2 param get /drone0/openvins config_path
```

On a level stationary drone, the IMU specific-force Z measurement should be near
-9.81 m/s2 for PX4 FRD or +9.81 m/s2 for MAVROS FLU. Use multiple samples and
confirm the publisher path; a frame_id string alone does not identify the axes.
Check that camera and IMU acquisition timestamps share the simulation timeline.
Nominal zero camera-to-IMU offset assumes that timeline is preserved.

## Validation scope

Preparation checks cover OpenCV YAML parsing, profile references, physical
camera geometry, FRD/FLU conversion, positive optical depth, projected feature
coordinates, monocular intrinsics and package installation of the five YAML files.
The installed OpenVINS executable is also used to check configuration loading.
Live camera/IMU reception, initialization and flight performance are not claimed
by these offline/configuration checks.
