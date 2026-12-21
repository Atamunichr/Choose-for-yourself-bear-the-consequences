#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
mode=${1:-check}
envfile=${LK_ENV:-$HOME/init_env.sh}
[[ -r "$envfile" ]] || { echo "Missing $envfile"; exit 1; }
if grep -q $'\r' "$envfile"; then echo "CRLF in $envfile; use an LF copy"; exit 1; fi
source "$envfile"
command -v ros2
command -v colcon
python3 -c 'import rclpy, sensor_msgs.msg, std_msgs.msg, yaml'
echo "user=$(whoami) ROS=$ROS_DISTRO lidar=$LIDAR_TYPE domain=${ROS_DOMAIN_ID:-0}"
input=${LK_INPUT:-/scan_raw}
output=${LK_OUTPUT:-/patrol/sectors}
replay=false
case "$mode" in
  check)
    ros2 node list
    ros2 topic list -t
    ros2 topic info -v "$input"
    ros2 bag --help >/dev/null
    exit ;;
  record)
    exec ros2 bag record -o "${2:?provide a new absolute bag path}" "$input" "$output" ;;
  replay|listen)
    replay=true
    [[ "${LK_TEST_DOMAIN:-}" != "${ROS_DOMAIN_ID:-0}" ]] || { echo "Replay domain matches live"; exit 1; }
    export ROS_DOMAIN_ID=${LK_TEST_DOMAIN:?choose an unused replay domain}
    input=/lk_replay/raw
    output=/lk_replay/sectors
    if [[ "$mode" == replay ]]; then
      raw=${LK_INPUT:-/scan_raw}
      exec ros2 bag play "${2:?provide bag path}" --topics "$raw" --remap "$raw:=$input"
    fi ;;
  start|build) ;;
  *) echo 'check | build | start | record PATH | listen | replay PATH'; exit 2 ;;
esac
if [[ "$mode" == build || ! -f install/lk_lidar/lib/lk_lidar/sectors ]]; then
  colcon build --base-paths . --packages-select lk_lidar
fi
[[ "$mode" == build ]] && exit 0
source install/local_setup.bash
exec ros2 run lk_lidar sectors --ros-args -r "/scan_raw:=$input" -r "/patrol/sectors:=$output" -p "yaw_deg:=${LK_YAW:-0.0}" -p "replay:=$replay" -p "max_age_ms:=${LK_MAX_AGE_MS:-1000}"
