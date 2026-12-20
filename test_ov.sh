#!/bin/bash
set -eu

package_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
config_path="$package_dir/config/quad-iris/mono/estimator_config.yaml"
log_dir="$(mktemp -d /tmp/ov-test.XXXXXXXX)"

echo ""
echo ""
echo "OpenVINS odometry logs in $log_dir"
echo ""
echo ""

exec ros2 launch as2_open_vins_isaac_sim openvins.launch.py \
  namespace:=drone0 \
  config_path:="$config_path" \
  state_log_dir:="$log_dir" \
  use_sim_time:=true "$@"

echo ""
echo ""
echo "OpenVINS odometry logs in $log_dir"
echo ""
echo ""
