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
shift 2

package_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
config_path="$package_dir/config/${type}/estimator_config_${autopilot}.yaml"
log_dir="$(mktemp -d /tmp/ov-test.XXXXXXXX)"



echo ""
echo ""
echo "OpenVINS config path in $config_path"
echo "OpenVINS odometry logs in $log_dir"
echo ""
echo ""


exec ros2 launch as2_open_vins_isaac_sim openvins.launch.py \
  namespace:=drone0 \
  config_path:="$config_path" \
  state_log_dir:="$log_dir" \
  autopilot:="$autopilot" \
  use_sim_time:=true "$@"

echo ""
echo ""
echo "OpenVINS config path in $config_path"
echo "OpenVINS odometry logs in $log_dir"
echo ""
echo ""
