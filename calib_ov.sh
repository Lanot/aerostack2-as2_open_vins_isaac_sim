#!/bin/bash
set -eu

package_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
config_path="$package_dir/config/quad-iris/mono/estimator_config.yaml"
#config_path="$package_dir/config/quad-iris/stereo/estimator_config.yaml"
namespace="${1:-drone0}"
log_dir="${OV_LOG_DIR:-/tmp}"

echo ""
echo ""
echo "OpenVINS odometry logs in $log_dir"
echo ""
echo ""


# The PX4 stereo profile uses relative topic names, just like openvins.launch.py.
echo "OpenVINS calibration namespace /${namespace#/}, state logs in $log_dir"
exec ros2 run ov_msckf run_subscribe_msckf --ros-args \
  -r "__ns:=/${namespace#/}" \
  -p config_path:="$config_path" \
  -p max_cameras:=1 \
  -p use_stereo:=false \
  -p use_sim_time:=true \
  -p calib_cam_extrinsics:=false \
  -p calib_cam_timeoffset:=true \
  -p save_total_state:=true \
  -p filepath_est:="$log_dir/ov_calib_est.txt" \
  -p filepath_std:="$log_dir/ov_calib_std.txt"

echo ""
echo ""
echo "OpenVINS odometry logs in $log_dir"
echo ""
echo ""

