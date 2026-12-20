# OpenVINS Calibration: Isaac Sim to a Physical Drone

This guide covers all 10 steps for preparing OpenVINS configuration files from Isaac Sim parameters and later calibrating the equivalent sensors on a physical drone.

**In simulation, extract known sensor parameters. On hardware, estimate those same parameters from recorded measurements.**

All topic names, paths, and numerical calibration examples below are illustrative. They have not been extracted from your scene or validated against your local OpenVINS build.

## What needs calibration?

| Calibration | What it describes | Isaac Sim | Physical drone |
|---|---|---|---|
| Camera intrinsics | Focal lengths, image center, distortion | Read settings and matching CameraInfo | Photograph a calibration target |
| IMU noise | Measurement noise and changing bias | Inspect the implemented noise model | Stationary recording and Allan deviation |
| Camera–IMU extrinsics | Relative position and orientation | Calculate from sensor transforms | Move the sensor assembly in front of a target |
| Time offset | Difference between sensor timestamps | Check measurement timestamps | Estimate during camera–IMU calibration |

Start with **one camera and one IMU**. Add the second camera after the first setup works.

## 1. Create a separate OpenVINS configuration directory

Copy a complete configuration directory from **your installed OpenVINS version**, such as `config/euroc_mav`, and rename the copy to `isaac_sim`.

Keep these three files together:

```text
isaac_sim/
    estimator_config.yaml
    kalibr_imu_chain.yaml
    kalibr_imucam_chain.yaml
```

| File | Contents |
|---|---|
| `estimator_config.yaml` | Estimator, initialization, and feature tracking settings |
| `kalibr_imu_chain.yaml` | IMU topic, noise parameters, and IMU intrinsic model |
| `kalibr_imucam_chain.yaml` | Camera topic, intrinsics, distortion, camera–IMU transform, and time offset |

Copying the complete files preserves parameters required by your version. **Replace the EuRoC calibration numbers; they do not describe your sensors.**

The launch example in Step 7 assumes the configuration is at `$HOME/openvins-config/isaac_sim/`. Adjust that path as needed.

References: [OpenVINS configuration tutorial](https://github.com/rpng/open_vins/blob/master/docs/gs-tutorial.dox), [example IMU configuration](https://github.com/rpng/open_vins/blob/master/config/euroc_mav/kalibr_imu_chain.yaml).

## 2. Identify the actual ROS sensor streams

Start Isaac Sim and inspect:

```bash
ros2 topic list -t
```

Find the raw image topic, its corresponding `camera_info`, and the IMU topic OpenVINS will consume.

Example names—replace these with your actual topics:

```text
/drone0/camera_nadir/image_raw
/drone0/camera_nadir/camera_info
/drone0/imu
```
OR
```text
/drone0/camera_nadir/color/image_raw
/drone0/camera_nadir/color/camera_info
/drone0/sensors/imu
```

Inspect messages and arrival rates:

```bash
ros2 topic echo /drone0/camera_nadir/camera_info --once --use-sim-time
ros2 topic echo /drone0/imu --once --use-sim-time
ros2 topic hz /drone0/camera_nadir/image_raw --use-sim-time
ros2 topic hz /drone0/imu --use-sim-time
```
OR
```text
ros2 topic echo /drone0/camera_nadir/color/camera_info --once --use-sim-time
ros2 topic echo /drone0/sensors/imu --once --use-sim-time
ros2 topic hz /drone0/camera_nadir/color/image_raw --use-sim-time
ros2 topic hz /drone0/sensors/imu --use-sim-time
```


Check use_sim_param:

```
ros2 param get /drone0/video_relay_camera use_sim_time
ros2 param get /drone0/video_relay_camera_nadir use_sim_time
```

Also inspect differences between consecutive `header.stamp` values. These give measurement intervals in simulation time. If the simulator runs below real time, wall-clock arrival frequency can be lower than the configured sensor frequency.

| Item | What to check |
|---|---|
| Image | Resolution, encoding, raw versus rectified, timestamp |
| CameraInfo | Intrinsic matrix, distortion model, coefficients, matching resolution |
| IMU | Frame, units, timestamps, measurement interval |
| Bridge | Axis rotations, unit conversions, filtering, resizing, timestamp handling |

The calibration must describe data **after any conversions performed by Pegasus or the ROS bridge**. A `frame_id` label alone does not prove that the numerical data use the corresponding axes.

## 3. Fill in the camera intrinsics

For a pinhole camera:

$$
K=\begin{bmatrix}
f_x&0&c_x\\
0&f_y&c_y\\
0&0&1
\end{bmatrix}
$$

The focal lengths $f_x,f_y$ and principal point $c_x,c_y$ are expressed in pixels.

| ROS CameraInfo field | OpenVINS field |
|---|---|
| `k[0]` | `intrinsics[0]`: $f_x$ |
| `k[4]` | `intrinsics[1]`: $f_y$ |
| `k[2]` | `intrinsics[2]`: $c_x$ |
| `k[5]` | `intrinsics[3]`: $c_y$ |
| `width`, `height` | `resolution: [width, height]` |
| Distortion model and coefficients | Corresponding supported model and coefficient ordering |

OpenVINS uses this ordering:

```yaml
intrinsics: [fx, fy, cx, cy]
```

Replace these symbolic values with numbers before loading the file.

For a centered ideal pinhole camera, cross-check against Isaac Sim settings:

$$
f_x=W\frac{f}{A_h},\qquad f_y=H\frac{f}{A_v}
$$

Here $f$ is focal length, $A_h,A_v$ are horizontal and vertical apertures, and $W,H$ are image dimensions. Focal length and aperture must use matching units. Some USD camera attributes use tenths of stage units, so avoid mixing raw USD values with other units.

Account for aperture offsets, cropping, resizing, and rectification. Prefer the effective calibration associated with the published image. Do not combine a rectified image with the original raw-image distortion parameters.

Use zero distortion only for an undistorted pinhole model. Simulated fisheye images need the appropriate supported distortion model.

References: [OpenVINS camera example](https://github.com/rpng/open_vins/blob/master/config/rpng_sim/kalibr_imucam_chain.yaml), [Isaac Sim cameras](https://docs.isaacsim.omniverse.nvidia.com/latest/sensors/isaacsim_sensors_camera.html).

## 4. Calculate the camera–IMU transform

This is usually the most error-prone step.

Use the **camera optical frame**:

| Axis | Direction |
|---|---|
| X | Right in the image |
| Y | Down in the image |
| Z | Forward through the lens |

The IMU frame must match the published acceleration and angular velocity axes. Do not assume it equals the drone body frame.

OpenVINS's `T_imu_cam` maps camera optical coordinates into IMU coordinates:

$$
\begin{bmatrix}p_I\\1\end{bmatrix}
=T_{I\leftarrow C}\begin{bmatrix}p_C\\1\end{bmatrix}
$$

The upper-left block is the rotation from camera to IMU. The translation is the camera optical center's position expressed in IMU coordinates, in meters.

If both sensor poses are known in the same world frame:

$$
T_{I\leftarrow C}
=\left(T_{W\leftarrow I}\right)^{-1}T_{W\leftarrow C}
$$

Use complete transforms including parents. Convert translations to meters. These equations use column-vector homogeneous transforms; adapt the USD matrix representation to this convention before applying them.

### Native USD camera axes

A native USD camera looks along local $-Z$, with $+Y$ upward. If the extracted camera pose still uses that frame, apply the optical-to-native-camera rotation:

$$
R_{\mathrm{USD}\leftarrow\mathrm{optical}}=\operatorname{diag}(1,-1,-1)
$$

Equivalently:

$$
T_{W\leftarrow C_{\mathrm{optical}}}
=T_{W\leftarrow C_{\mathrm{USD}}}
\begin{bmatrix}
1&0&0&0\\
0&-1&0&0\\
0&0&-1&0\\
0&0&0&1
\end{bmatrix}
$$

Apply this conversion only once. A ROS-oriented camera API or bridge may already apply it.

### Example: a forward-facing camera

Assume the IMU uses X forward, Y left, Z up. The camera looks straight forward, with the image upright, and its optical center is 10 cm forward and 3 cm below the IMU:

```yaml
T_imu_cam:
  - [ 0.0,  0.0,  1.0,  0.10]
  - [-1.0,  0.0,  0.0,  0.00]
  - [ 0.0, -1.0,  0.0, -0.03]
  - [ 0.0,  0.0,  0.0,  1.00]
```

This example is explanatory. **Your nadir camera needs a different rotation.**

References: [OpenVINS transform example](https://github.com/rpng/open_vins/blob/master/config/rpng_sim/kalibr_imucam_chain.yaml), [Isaac Sim cameras](https://docs.isaacsim.omniverse.nvidia.com/latest/sensors/isaacsim_sensors_camera.html).

## 5. Fill in the camera file and time offset

This complete single-camera example describes the illustrative forward-facing camera from Step 4. **Replace its topic and all calibration numbers with your own values.**

```yaml
%YAML:1.0

cam0:
  camera_model: pinhole
  distortion_model: radtan
  intrinsics: [320.0, 320.0, 320.0, 240.0]
  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]
  resolution: [640, 480]
  rostopic: /drone0/camera_forward/image_raw
  cam_overlaps: []

  T_imu_cam:
    - [ 0.0,  0.0,  1.0,  0.10]
    - [-1.0,  0.0,  0.0,  0.00]
    - [ 0.0, -1.0,  0.0, -0.03]
    - [ 0.0,  0.0,  0.0,  1.00]

  timeshift_cam_imu: 0.0
```

The time convention is:

$$
t_{\mathrm{imu}}=t_{\mathrm{camera}}+\mathrm{timeshift\_cam\_imu}
$$

The offset is in seconds. Zero is appropriate when both timestamps identify actual measurement times on the same simulation clock.

Rendering or transport latency does not automatically imply a measurement timestamp offset. Check which instant each `header.stamp` represents; do not estimate the offset from arrival times alone.

Reference: [Kalibr YAML formats](https://github.com/ethz-asl/kalibr/wiki/yaml-formats).

## 6. Prepare the IMU configuration

Update these fields in your copied `kalibr_imu_chain.yaml`:

| Field | What to enter |
|---|---|
| `rostopic` | Actual IMU topic |
| `update_rate` | Measurement rate in simulation time |
| `accelerometer_noise_density` | Continuous-time acceleration white-noise density |
| `gyroscope_noise_density` | Continuous-time angular-rate white-noise density |
| `accelerometer_random_walk` | Accelerometer bias random-walk strength |
| `gyroscope_random_walk` | Gyroscope bias random-walk strength |

### Read the parameters from Pegasus `imu.py`

For a Pegasus-based Isaac Sim scene, the IMU noise parameters come from the Python IMU model. They are not properties of the camera calibration or the Iris USD asset.

Inspect your installed constructor:

```bash
sed -n '45,64p' \
  ~/sim/IsaacSim-Extensions/PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/logic/sensors/imu.py
```

`IMU.__init__(config={})` reads nested dictionaries. Each `.get(key, default)` uses your supplied value or the constructor default when the key is missing. Inspect the actual constructor: its docstring example lists a different update rate.

| OpenVINS field | Pegasus configuration key | IMU object attribute |
|---|---|---|
| `accelerometer_noise_density` | `accelerometer.noise_density` | `_accelerometer_noise_density` |
| `gyroscope_noise_density` | `gyroscope.noise_density` | `_gyroscope_noise_density` |
| `accelerometer_random_walk` | `accelerometer.random_walk` | `_accelerometer_random_walk` |
| `gyroscope_random_walk` | `gyroscope.random_walk` | `_gyroscope_random_walk` |

The dotted keys denote nested mappings: `accelerometer.noise_density` means `config["accelerometer"]["noise_density"]`.

These are continuous-time noise strengths. Pegasus already converts white-noise density to per-sample standard deviation using `noise_density / sqrt(dt)`. Copy the density itself into OpenVINS; do not multiply it by the square root of the measurement rate.

To read a scene's actual configured values, put this diagnostic after `config.sensors` and any rate overrides have been configured in the scene setup:

```python
imu = next(sensor for sensor in config.sensors if sensor.sensor_type == "IMU")

for name in (
    "accelerometer_noise_density",
    "gyroscope_noise_density",
    "accelerometer_random_walk",
    "gyroscope_random_walk",
):
    print(f"{name}: {getattr(imu, '_' + name)}")

print(f"update_rate: {imu.update_rate}")
```

This prints the configured settings. Check the implementation caveats below before assuming that every value affects the generated measurements.

### Default Pegasus IMU parameters for Iris

In the inspected local installation, `IrisConfig` in the following file creates a default `IMU()` without any override dictionary:

```text
~/sim/IsaacSim-Extensions/PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/logic/vehicles/multirotors/iris.py
```

```python
self.sensors = [Barometer(), IMU(), Magnetometer(), GPS()]
```

Consequently, Iris uses the constructor defaults below. These are Pegasus simulation defaults, not a calibration of a physical Iris or Pixhawk IMU.

| Pegasus setting | Constructor default | Units |
|---|---|---|
| `update_rate` | `250.0` | Hz |
| `gyroscope.noise_density` | `0.0003393695767766752` | rad/s/sqrt(Hz) |
| `gyroscope.random_walk` | `3.878509448876288e-05` | rad/s^2/sqrt(Hz) |
| `gyroscope.bias_correlation_time` | `1000.0` | s |
| `gyroscope.turn_on_bias_sigma` | `0.008726646259971648` | rad/s |
| `accelerometer.noise_density` | `0.004` | m/s^2/sqrt(Hz) |
| `accelerometer.random_walk` | `0.006` | m/s^3/sqrt(Hz) |
| `accelerometer.bias_correlation_time` | `300.0` | s |
| `accelerometer.turn_on_bias_sigma` | `0.196` | m/s^2 |

Your AS2 project's `spawn_vehicle()` also creates `MultirotorConfig()`, whose default sensors include the same `IMU()`. Its subsequent `configure_sensor_rates()` call can override the rate through `simulation.sensor_rates.imu`; this does not change the noise strengths. Verify the actual object if a different scene or custom configuration is used.

### Configured defaults versus the current generated measurements

The inspected local `imu.py` has the following implementation defects:

| Implementation detail | Effect |
|---|---|
| Gyroscope `tau_g` reads `_accelerometer_bias_correlation_time` | Gyro bias uses 300 s with defaults, despite its own configured 1000 s value |
| Accelerometer bias update uses `np.random.rand()` | Bias increments are positive uniform samples, not zero-mean Gaussian samples |
| Adding `_accelerometer_bias[i]` to acceleration is commented out | Configured accelerometer random walk is absent from the measurement output |
| Both `turn_on_bias_sigma` values are stored but never applied | Initial biases start at zero instead of being sampled from those distributions |

For the unmodified implementation and direct Pegasus IMU output, the corresponding noise entries are therefore:

```yaml
imu0:
  accelerometer_noise_density: 0.004
  gyroscope_noise_density: 0.0003393695767766752

  # Current implementation does not add accelerometer bias to measurements.
  accelerometer_random_walk: 0.0
  gyroscope_random_walk: 3.878509448876288e-05
```

This excerpt belongs inside the complete IMU configuration. **Do not use `accelerometer_random_walk: 0.006` as a description of the current measurements unless the accelerometer bias implementation has been corrected.** After correction, its configured default driving-noise strength is `0.006`; confirm the actual measurements and model before using it.

Pegasus uses a first-order Gauss–Markov bias model with finite correlation time. OpenVINS/Kalibr models bias as a random walk. Using the same driving-noise strength is a short-timescale approximation, not an identical long-term model. Correlation times and turn-on bias standard deviations are additional simulator settings, not additional fields among the four OpenVINS noise parameters.

These findings describe the inspected local source. Recheck after a Pegasus update. If OpenVINS receives data filtered or relayed through PX4, ArduPilot, or MAVROS, characterize that actual stream separately.

Preserve the remaining model fields required by your installed version. Ensure any intrinsic correction matrices describe corrections that have not already been applied upstream.

### Noise density versus per-sample noise

Inspect the simulator implementation before copying numbers. A parameter called standard deviation may represent per-sample noise rather than continuous-time noise density.

For independent white noise generated at interval $\Delta t$:

$$
\sigma_{\mathrm{sample}}=\frac{\sigma_{\mathrm{density}}}{\sqrt{\Delta t}}
$$

For Brownian bias increments:

$$
\sigma_{\mathrm{bias\ increment}}=\sigma_{\mathrm{random\ walk}}\sqrt{\Delta t}
$$

These relationships assume the corresponding noise model. Filtering and subsampling can change their applicability. A fixed initial bias is different from bias random walk.

A ROS covariance, per-sample standard deviation, continuous-time noise density, and bias random walk are not interchangeable quantities.

### Stationary IMU checks

- Angular velocity should be near zero.
- Acceleration magnitude should be approximately the configured gravity magnitude, usually $9.81\ \mathrm{m/s^2}$.
- For a level, upward-Z IMU, acceleration should be approximately `[0, 0, +9.81]`.
- Acceleration must be in $\mathrm{m/s^2}$ and angular velocity in $\mathrm{rad/s}$.

OpenVINS needs accelerometer **specific force**. A gravity-removed stream that reads zero while stationary is unsuitable. Isaac's IMU API distinguishes these outputs; verify the publisher in your integration too.

References: [Kalibr IMU noise model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model), [OpenVINS IMU example](https://github.com/rpng/open_vins/blob/master/config/euroc_mav/kalibr_imu_chain.yaml), [Isaac Sim 6.2 IMU API](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/py/source/extensions/isaacsim.sensors.experimental.physics/docs/index.html).

## 7. Configure and validate OpenVINS in simulation

Initially keep the known simulation calibration fixed. Edit these entries in the complete estimator configuration. **This excerpt does not replace the full file.**

```yaml
max_cameras: 1
use_stereo: false

calib_cam_intrinsics: false
calib_cam_extrinsics: false
calib_cam_timeoffset: false
calib_imu_intrinsics: false

gravity_mag: 9.81
downsample_cameras: false

relative_config_imu: "kalibr_imu_chain.yaml"
relative_config_imucam: "kalibr_imucam_chain.yaml"
```

Match `gravity_mag` to the actual simulation gravity. Disabling online calibration initially helps reveal mistakes in the supplied parameters.

### Launch

1. Source ROS and your simulation workspace in the simulator terminal.
2. Start your existing Isaac Sim launch command with the intended camera and IMU publishers enabled. The exact command depends on your local project and world configuration.
3. Source ROS and your OpenVINS workspace in another terminal.
4. Confirm the image and IMU topics are arriving.
5. Launch OpenVINS:

```bash
ros2 launch ov_msckf subscribe.launch.py \
  config_path:="$HOME/openvins-config/isaac_sim/estimator_config.yaml" \
  max_cameras:=1 \
  use_stereo:=false \
  rviz_enable:=true
```

Adjust the configuration path. Explicit camera arguments matter because the upstream launch file supplies its own defaults. Check your installed launch file if its arguments differ.

Use one consistent measurement time base. Configure nodes that use the ROS clock, such as RViz, for the simulator's `/clock` as appropriate. This does not repair inconsistent sensor header timestamps.

### Validate

1. Begin stationary with textured scenery visible.
2. Allow initialization, then begin gentle motion.
3. Translate along each axis and rotate slowly.
4. Return to the starting position.
5. Compare against Isaac ground truth after aligning trajectory frames and accounting for the IMU's position.

Check movement direction, distance scale, gravity alignment, and absence of rapid divergence. Compare matching timestamps and the same physical point on the vehicle.

### Add the second camera later

For forward and nadir cameras with little shared view, use independent tracking with `use_stereo: false`. Add `cam1` with its own intrinsics and camera–IMU transform. Set `max_cameras` to 2 in both configuration and launch arguments.

The upstream implementation uses a shared camera-to-IMU time offset. Synchronize the camera streams appropriately; do not assume independent timing offsets are estimated for every camera.

References: [Estimator configuration](https://github.com/rpng/open_vins/blob/master/config/euroc_mav/estimator_config.yaml), [ROS 2 launch file](https://github.com/rpng/open_vins/blob/master/ov_msckf/launch/subscribe.launch.py), [camera and timing loader](https://github.com/rpng/open_vins/blob/master/ov_init/src/init/InertialInitializerOptions.h).

## 8. On the physical drone: calibrate camera intrinsics

Use **Kalibr** and an accurately measured Aprilgrid.

1. Fix camera resolution, focus, and lens settings to their operational values.
2. Mount the target flat and measure actual tag dimensions; do not rely only on printer scale.
3. Configure the target YAML to match that geometry.
4. Record the target at different distances and angles, covering the image center, edges, and corners.
5. Keep images sharp and well illuminated.
6. Run camera calibration.

Inside a configured Kalibr environment:

```bash
kalibr_calibrate_cameras \
  --bag camera_intrinsics.bag \
  --topics /camera/image_raw \
  --models pinhole-radtan \
  --target aprilgrid.yaml
```

Choose a fisheye model when appropriate. This example assumes a pinhole camera with radial-tangential distortion.

Inspect the PDF report and the distribution of reprojection errors. The OpenVINS guide describes approximately **0.2–0.5 pixel** errors as a good result; assess the entire report rather than only one average number.

For camera intrinsics, you can move the board while the camera remains stationary.

Upstream Kalibr uses ROS 1 bags. With ROS 2 Jazzy, use a compatible calibration environment and convert recordings to a supported format while preserving message timestamps. A ROS 2 recording directory is not interchangeable with a ROS 1 `.bag` file.

References: [Kalibr camera calibration](https://github.com/ethz-asl/kalibr/wiki/multiple-camera-calibration), [OpenVINS calibration guide](https://docs.openvins.com/gs-calibration.html).

## 9. On the physical drone: measure IMU noise

Use the IMU stream you will actually feed to OpenVINS, with the intended rate and filtering settings.

1. Warm up the electronics.
2. Keep the assembly completely stationary, with motors off.
3. Record several hours of data. Overnight recording helps characterize slower bias behavior; the OpenVINS guide describes even longer stationary recordings.
4. Analyze the data with an Allan-deviation tool such as `allan_variance_ros` in a compatible environment.
5. Transfer the four estimated parameters into the OpenVINS IMU configuration.
6. Keep the recording, plots, sensor settings, and final values for reproducibility.

The parameters are:

```text
accelerometer_noise_density
accelerometer_random_walk
gyroscope_noise_density
gyroscope_random_walk
```

This characterizes noise. It does **not** replace accelerometer scale calibration, axis alignment calibration, or other deterministic corrections. It also does not model every vibration effect present in flight.

A different IMU, rate, filtering configuration, or upstream correction pipeline may need different parameters.

References: [OpenVINS IMU calibration](https://docs.openvins.com/gs-calibration.html), [Kalibr noise model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model), [allan_variance_ros](https://github.com/ori-drs/allan_variance_ros).

## 10. On the physical drone: calibrate camera–IMU geometry and timing

Keep the camera and IMU rigidly mounted in their final relative positions. Perform this as a bench calibration with motors disabled.

### Record dynamic motion

1. Fix the Aprilgrid in place.
2. Record images and IMU measurements together.
3. Move the complete sensor assembly in front of the target.
4. Include translations and rotations around all three axes.
5. Keep the target visible and avoid blur, shocks, or motion around only one axis.
6. Verify that timestamps use a common clock and have consistent spacing.

Moving only the board is sufficient for camera intrinsics. **Camera–IMU calibration requires moving the sensor assembly** so visual and inertial measurements describe the same motion.

Camera rates around 20–30 Hz and IMU rates around 200–500 Hz are useful starting points. Timestamp quality and motion quality matter more than simply setting a high rate.

### Run Kalibr

Supply the camera calibration from Step 8, IMU statistics from Step 9, target description, and dynamic recording:

```bash
kalibr_calibrate_imu_camera \
  --bag camera_imu_motion.bag \
  --cam camera_intrinsics-camchain.yaml \
  --imu imu.yaml \
  --target aprilgrid.yaml
```

Here `imu.yaml` is in Kalibr's expected input format. Do not assume the nested OpenVINS `kalibr_imu_chain.yaml` can be passed unchanged to every Kalibr version.

Kalibr estimates the relative transform and time offset. Inspect its report, especially timestamp spacing and visual/inertial residuals. Repeat with another recording to check repeatability.

### Transfer the transform correctly

Kalibr outputs `T_cam_imu`, mapping **IMU coordinates to camera coordinates**. To populate OpenVINS's `T_imu_cam`, invert the matrix:

$$
T_{\mathrm{imu\_cam}}
=T_{\mathrm{cam\_imu}}^{-1}
=\begin{bmatrix}
R^\top&-R^\top t\\
0&1
\end{bmatrix}
$$

**Do not simply rename the key.** Keep the documented time-offset convention:

$$
t_{\mathrm{imu}}=t_{\mathrm{camera}}+\mathrm{timeshift\_cam\_imu}
$$

Validate the completed configuration on a separate motion recording before using the estimate for drone control. Keep the measured offline calibration as the baseline. Enable online calibration only when additional corrections are needed and the motion can make them observable.

References: [Kalibr camera–IMU calibration](https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration), [Kalibr YAML conventions](https://github.com/ethz-asl/kalibr/wiki/yaml-formats), [OpenVINS transform example](https://github.com/rpng/open_vins/blob/master/config/rpng_sim/kalibr_imucam_chain.yaml).

## First practical exercise for your Isaac Sim setup

Collect these for one camera and the intended IMU:

- Published CameraInfo and matching raw image dimensions.
- Published IMU axes, units, and measurement timestamps.
- Complete camera optical-frame and IMU transforms in a common frame.
- Implemented IMU noise model and parameter units.

These establish the geometry and measurement model needed to replace the illustrative values.

This guide documents preparation and validation. It does not claim that scene-specific calibration files have been generated or that an Isaac Sim/OpenVINS run has been completed.

## Online camera–IMU calibration during flight

OpenVINS can estimate `T_imu_cam` and `timeshift_cam_imu` while processing images and IMU measurements during flight. Enable its online calibration and use Python to export the estimates.

For a rigidly mounted camera, the camera–IMU transform stays constant as the drone moves. Online calibration improves the estimate of that constant transform; it is not a model for a freely moving gimbal.

| Approach | What it does |
|---|---|
| Read Isaac Sim sensor poses | Calculates the known simulator transform; useful for initialization and validation |
| OpenVINS online calibration | Estimates geometry and timing from images and IMU measurements; also applicable to the physical drone |

### 1. Supply reasonable initial values

OpenVINS still needs an initial camera–IMU transform and time offset:

- In Isaac Sim, obtain the initial transform from the known sensor poses.
- On hardware, start with measured mounting geometry or an offline calibration.
- Start with `timeshift_cam_imu: 0.0` when synchronized measurement timestamps justify it.
- Do not use an identity transform unless the camera optical axes and IMU axes actually coincide.

The coordinate and time conventions remain:

$$
\begin{bmatrix}p_I\\1\end{bmatrix}
=T_{\mathrm{imu\_cam}}\begin{bmatrix}p_C\\1\end{bmatrix}
$$

$$
t_{\mathrm{imu}}=t_{\mathrm{camera}}+\mathrm{timeshift\_cam\_imu}
$$

An initial guess is necessary; online calibration does not guarantee recovery from arbitrary mounting or timestamp errors.

### 2. Enable online calibration and check clocks

In the complete `estimator_config.yaml`, set:

```yaml
calib_cam_extrinsics: true
calib_cam_timeoffset: true

# Keep known intrinsics fixed while estimating geometry and timing.
calib_cam_intrinsics: false
calib_imu_intrinsics: false
```

These flags enable estimation inside OpenVINS. Python does not need to implement a separate calibration solver.

Check simulation timestamps before estimating the offset. In the inspected local project:

- Pegasus's `ROS2Backend.update_imu_data()` stamps IMU messages with `self.node.get_clock().now()`.
- The project's camera helper explicitly sets `useSystemTime` to `False`.

Verify that the IMU publisher uses `use_sim_time=true`, or otherwise timestamps its measurements consistently with the camera. Setting `use_sim_time` on OpenVINS alone does not fix timestamps produced by another node. A constant offset cannot compensate for mixing wall time and simulation time, especially when the simulator's real-time factor changes.

The offset describes measurement timestamp alignment, not message arrival latency. Clock drift and variable timestamp jitter also require attention beyond a single constant offset.

### 3. Run OpenVINS with calibration logging

For the quad-iris PX4 stereo profile, start Isaac Sim and the PX4 IMU bridge. Source ROS 2 and the OpenVINS workspace. From the Aerostack2 workspace root, run one estimator using the [calibration script](../calib_ov.sh).

```bash
cd ~/workspaces/aerostack2_ws
./src/as2_open_vins_isaac_sim/calib_ov.sh
```

The script defaults to `/drone0`. For another vehicle, pass its name as the first argument, e.g. `./src/as2_open_vins_isaac_sim/calib_ov.sh drone1`. The three sensor names in the chain files are relative. A direct `ros2 run` needs `--ros-args -r __ns:=/drone0` to match the project launch. Look for `Publishing: /drone0/poseimu` at startup. OpenVINS prints the input names before namespace resolution.

In another sourced terminal, check the resolved subscriptions and samples.

```bash
ros2 node info /drone0/run_subscribe_msckf
ros2 topic echo /drone0/bridge/fmu/out/imu --once --field header.stamp
ros2 topic echo /drone0/stereo_camera_nadir/left/image_raw --once --field header.stamp
ros2 topic echo /drone0/stereo_camera_nadir/right/image_raw --once --field header.stamp
```

Both image streams must form timestamped stereo pairs. IMU stamps must advance past the image stamps after the time offset correction. In this PX4 setup the bridge uses `VehicleImu.timestamp_sample`. Compare its time base with the images, especially if the simulator and PX4 started separately. If a stream is missing, inspect its publishers and QoS with `ros2 topic info -v <topic>`.

| File | Contents |
|---|---|
| `/tmp/ov_calib_est.txt` | Estimated state, including camera geometry and time offset |
| `/tmp/ov_calib_std.txt` | Estimated parameter uncertainties |

OpenVINS replaces both logs at startup. Set `OV_LOG_DIR` to a different directory to retain a previous run. A header alone means logging opened, but no initialized state has been written. The [ROS 2 visualizer](https://github.com/rpng/open_vins/blob/master/ov_msckf/src/ros/ROS2Visualizer.cpp) writes rows only after initialization and a state update.

### 4. Use motion that reveals the calibration

Keep the simulated rig still for about three seconds of simulation time with textured ground visible in both cameras. Then start a short, distinct acceleration that moves features across the images. With `try_zupt: false` and a two-second initialization window, the static initializer waits for a transition from rest to motion. Waiting at rest for initialization can stall here.

Check the console and logs as the simulator runs.

| Observation | What to check |
|---|---|
| No `[TIME]` or `[init]` messages after spinning starts | Verify the namespace, active publishers, QoS and sensor timestamps in step 3. |
| `not enough feats` | Check that both cameras see textured ground in focus. |
| `no accel jerk detected` | Start moving after the stationary interval. |
| `[init]: successful initialization` | Keep streaming. Run `wc -l /tmp/ov_calib_{est,std}.txt` twice and verify both counts grow past one. |

Once rows are accumulating, vary the simulated motion while keeping the ground in view.

- Translate forward/backward and sideways.
- Change altitude.
- Include changing roll, pitch, and yaw.
- Vary angular velocity instead of maintaining a single constant rotation rate.

Hovering or moving straight at constant speed does not provide enough information to identify all parameters reliably. Translation and changes in orientation improve observability. No calibration board is required for this feature-based online estimation; reliable image features and a suitable initial calibration are still required.

Use the simulator to establish the procedure before using online estimates in physical flight.

### 5. Export the current estimate with Python

Use the included [export_online_calibration.py](../scripts/export_online_calibration.py) once the estimate log contains data. It reads the latest complete estimated-state row and prints the camera-to-IMU transform and time offset for every configured camera.

The exporter matches the state-log layout in the inspected local OpenVINS source. Recheck the layout after changing OpenVINS versions. The relevant fields use zero-based indices:

| State-log field | Position |
|---|---|
| IMU timestamp | `row[0]` |
| Camera-to-IMU time offset | `row[17]` |
| Camera count | `row[18]` |
| Camera calibration block | Starts at `19 + 15 * camera_index` |
| Camera block contents | 8 intrinsic/distortion values, 4 JPL quaternion values, 3 translation values |

OpenVINS stores its internal extrinsic rotation using the JPL quaternion convention and stores the IMU position expressed in the camera frame. The script converts both into `T_imu_cam`. Treating the logged quaternion as an ordinary Hamilton quaternion for the same rotation would produce the wrong transform.

From the Aerostack2 workspace root, preview the result while OpenVINS is running or after stopping it.

```bash
python3 src/as2_open_vins_isaac_sim/scripts/export_online_calibration.py /tmp/ov_calib_est.txt
```

To save a candidate YAML fragment, use the estimate log from the same run. Substitute the chosen log directory if you set `OV_LOG_DIR`.

```bash
python3 src/as2_open_vins_isaac_sim/scripts/export_online_calibration.py /tmp/ov_calib_est.txt \
  > online_calibration_candidate_px4.yaml
```

The script ignores an incomplete final row while OpenVINS is appending data. Its quaternion/transform conversion and two-camera handling were checked with synthetic data. It has not been validated against a completed flight in this project.

**The output is a candidate estimate, not proof that calibration has converged.** It is also a YAML fragment, not a complete replacement for `kalibr_imucam_chain.yaml`.

### 6. Assess convergence and retain an accepted calibration

Before adopting the result:

1. Inspect parameter histories across further varied motion; estimates should stabilize rather than simply reach one plausible value.
2. Check the uncertainties in the deviation log and remember that covariance alone does not prove the absence of modeling or timing errors.
3. In Isaac Sim, compare against the known camera–IMU transform and the expected timestamp relationship.
4. Repeat on another trajectory or recording to assess consistency.
5. Merge accepted `T_imu_cam` and `timeshift_cam_imu` values into the existing camera configuration, preserving intrinsics, distortion, topics, and resolution.

OpenVINS already uses the estimated parameters internally during flight. Rewriting its YAML repeatedly is unnecessary and does not automatically update a running instance. Export an accepted calibration for subsequent runs.

For multiple cameras, the inspected implementation uses a shared camera-to-IMU time offset. Ensure appropriate camera synchronization rather than assuming independent offsets are estimated for every camera.

References: [OpenVINS sensor calibration](https://docs.openvins.com/gs-calibration.html), [estimator calibration options](https://github.com/rpng/open_vins/blob/master/config/euroc_mav/estimator_config.yaml), [state-log implementation](https://github.com/rpng/open_vins/blob/master/ov_msckf/src/ros/ROSVisualizerHelper.cpp), [ROS 2 visualizer and logging](https://github.com/rpng/open_vins/blob/master/ov_msckf/src/ros/ROS2Visualizer.cpp).
