# GPS visualization

`gps_to_tf` subscribes to relative `sensors/gps` (`sensor_msgs/msg/NavSatFix`)
using sensor-data QoS. It converts WGS84 latitude, longitude and ellipsoid altitude
through ECEF into a local east/north/up frame, in metres. It uses the first valid
fix as the origin unless a datum is configured explicitly.

With namespace `drone0`, its outputs are:

- TF: `drone0/gps_enu` -> `drone0/gps_link`.
- `/drone0/path_gps`: `nav_msgs/msg/Path`, reliable, transient local, depth 1.

The launch file runs the node by default; disable it with `gps:=false`.
The GPS mesh publisher uses `drone0/gps_link` and topic `/drone0/marker_gps`.
GPS supplies position only. The mesh has identity orientation in ENU and therefore
does not show aircraft attitude or heading. Positions correspond to the GPS
antenna; no antenna-to-body offset is applied.

## Build and run

```bash
cd /home/tolik/workspaces/aerostack2_ws
colcon build --symlink-install --packages-select as2_open_vins_isaac_sim
source install/setup.bash
ros2 launch as2_open_vins_isaac_sim openvins.launch.py namespace:=drone0 rviz:=true
```

For GPS-only visualization set RViz Fixed Frame to `drone0/gps_enu`.
To overlay OpenVINS, provide an aligned TF between `global` and
`drone0/gps_enu`. The bridge deliberately does not assume those frames have the
same origin or yaw. Do not add an identity transform unless that alignment is
known to hold. The input NavSatFix `header.frame_id` does not change the WGS84
coordinate conversion.

Standalone (stop any launch-managed copy first):

```bash
ros2 run as2_open_vins_isaac_sim gps_to_tf --ros-args \
  -r __ns:=/drone0 -p use_sim_time:=true
ros2 run tf2_ros tf2_echo drone0/gps_enu drone0/gps_link
```

The first command keeps running; use a second terminal for `tf2_echo`.
To choose a fixed geographic origin, add these parameters to the node:

```text
-p use_first_fix:=false
-p origin_latitude:=50.0
-p origin_longitude:=30.0
-p origin_altitude:=100.0
```

These are example coordinates; use your actual datum and ellipsoid altitude.
Other startup parameters are `reference_frame`, `child_frame` and
`max_path_poses` (default 10000). Remap input/output with `-r sensors/gps:=...`
and `-r path_gps:=...`. If overriding the child frame, update the GPS mesh's
frame too. Changing datum/frame parameters requires a node restart.

TF and path use the GPS measurement timestamp. Invalid/no-fix measurements and
non-increasing measurement timestamps are ignored. An observed backwards ROS
clock jump clears the path and reinitializes a first-fix origin, supporting a
simulator reset. Keep `use_sim_time` consistent with the GPS publisher.
