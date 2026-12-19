#!/bin/bash

autopilot="${1:-}"

case "$autopilot" in
    px4|ardupilot) ;;
    *)
        printf 'Invalid autopilot: "%s". Expected px4 or ardupilot.\n' "$type" >&2
        exit 1
        ;;
esac


config_path="/home/tolik/workspaces/aerostack2_ws/src/as2_open_vins_isaac_sim/config/quad-iris/stereo/estimator_config.yaml"

echo
echo
echo "openvins.launch.py config file "
echo $config_path
echo
echo

# ros2 launch as2_open_vins_isaac_sim openvins.launch.py namespace:=drone0 rviz:=true use_sim_time:=true

# PX4 DDS bridge: FRD IMU samples.
#or
# ArduPilot through MAVROS: FLU IMU samples. Run instead of the PX4 command.
ros2 launch as2_open_vins_isaac_sim openvins.launch.py \
  namespace:=drone0 use_sim_time:=true \
  config_path:=$config_path
