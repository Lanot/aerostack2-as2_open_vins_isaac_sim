#!/bin/bash
set -eu

autopilot="${1:-}"
case "$autopilot" in
    px4|ardupilot) ;;
    *)
        printf 'Invalid autopilot: "%s". Expected px4 or ardupilot.\n' \
            "$autopilot" >&2
        exit 1
        ;;
esac

type="${2:-}"
case "$type" in
    quad-iris-mono|quad-iris-stereo) ;;
    *)
        printf 'Invalid type: "%s". Expected quad-iris-mono or quad-iris-stereo.\n' \
            "$type" >&2
        exit 1
        ;;
esac

package_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
config_path="$package_dir/config/${type}/estimator_config_${autopilot}.yaml"
#config_path="$package_dir/config/quad-iris/quad-iris-stereo/estimator_config_px4.yaml"
namespace="${1:-drone0}"
log_dir="${OV_LOG_DIR:-/tmp}"

echo ""
echo ""
echo "OpenVINS config path in $config_path"
echo "OpenVINS odometry logs in $log_dir"
echo ""
echo ""


# The PX4 quad-iris-stereo profile uses relative topic names, just like openvins.launch.py.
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
echo "OpenVINS config path in $config_path"
echo "OpenVINS odometry logs in $log_dir"
echo ""
echo ""

