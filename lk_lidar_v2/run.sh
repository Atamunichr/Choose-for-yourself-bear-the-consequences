#!/usr/bin/env bash
# 请用 bash run.sh 运行，避免把 ROS 环境带回当前终端。
if [[ ${BASH_SOURCE[0]} != "$0" ]]; then
    echo '请运行 bash run.sh，勿 source 此脚本。' >&2
    return 2
fi
set -eo pipefail
fail() { printf '错误：%s\n' "$*" >&2; exit 2; }
usage() {
    cat <<'EOF'
bash run.sh check | probe | build | start | listen | record PATH
bash run.sh preflight | monitor
LK_REPLAY_DOMAIN=67 bash run.sh replay PATH
LK_REPLAY_DOMAIN=67 bash run.sh listen-replay
参数、工作区和回放限制见 DEPLOY.md。请在 MentorPi 容器的 Bash 中使用 LF 换行。
EOF
}
action=${1:-help}
case "$action" in
    help|-h|--help) usage; exit 0 ;;
    check|probe|preflight|monitor|build|start|listen|listen-replay) [[ $# == 1 ]] || fail '此命令不接受路径。' ;;
    record|replay)
        [[ $# == 2 && -n $2 && $2 != *$'\n'* && $2 != *$'\r'* ]] || fail '请提供一个有效的包目录路径。'
        bag=$2
        [[ $bag == /* ]] || bag=$PWD/$bag
        if [[ $action == record ]]; then
            [[ ! -e $bag && ! -L $bag && $bag != */ ]] || fail '录包目录必须为新名称，末尾请勿加 /。'
            parent=$(dirname -- "$bag")
            [[ -d $parent && -w $parent ]] || fail '请先创建可写的父目录。'
        else
            [[ -r "$bag/metadata.yaml" ]] || fail '请指向包含 metadata.yaml 的 rosbag2 目录。'
        fi ;;
    *) usage >&2; exit 2 ;;
esac

src=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
ws=${HOME:?}/lk_lidar_v2_ws
pkg=lk_lidar_v2
init=$HOME/init_env.sh
[[ -r $init ]] || fail '请在容器中检查 ~/init_env.sh。'
# 使用进程替换过滤行尾 CR，不修改厂家脚本。ROS 安装脚本会引用未定义变量。
source <(sed 's/\r$//' "$init")
[[ ${ROS_DISTRO:-} == humble ]] || fail '需要 ROS 2 Humble，请核对 ~/init_env.sh 的两个工作区。'
for tool in python3 ros2; do
    command -v "$tool" >/dev/null || fail "环境缺少 $tool"
done
scan=${LK_SCAN_TOPIC:-/scan_raw}
sectors=${LK_SECTORS_TOPIC:-/patrol/sectors}
for topic in "$scan" "$sectors"; do
    [[ $topic =~ ^(/[A-Za-z_][A-Za-z_0-9]*)+$ ]] || fail "话题需为绝对 ROS 名称：$topic"
done
[[ $scan != "$sectors" ]] || fail '输入输出话题不能相同。'
live=${ROS_DOMAIN_ID:-0}
[[ $live =~ ^[0-9]{1,3}$ ]] || fail '请检查在线 ROS_DOMAIN_ID。'
if [[ $action == replay || $action == listen-replay ]]; then
    domain=${LK_REPLAY_DOMAIN:-}
    [[ $domain =~ ^[1-9][0-9]?$ ]] || fail '请显式指定未使用的 LK_REPLAY_DOMAIN（1 至 99）。'
    (( domain != 10#$live )) || fail '回放域不能与在线域相同。'
    export ROS_DOMAIN_ID="$domain" ROS_LOCALHOST_ONLY=1
    printf '本机回放域 %s，在线域 %s\n' "$domain" "$live"
fi

case "$action" in
    preflight|monitor)
        cd -- "$src"
        exec python3 -B -m lk_lidar_v2.inspect_ros "$action" --scan "$scan" --sectors "$sectors" ;;
    probe)
        ros2 node list
        ros2 topic list -t
        ros2 topic info -v "$scan"
        [[ $(ros2 topic type "$scan") == sensor_msgs/msg/LaserScan ]] || fail '请输入唯一的 LaserScan 话题。'
        timeout 10s ros2 topic echo "$scan" sensor_msgs/msg/LaserScan --once \
            --qos-reliability best_effort --field header || fail '未读取到雷达帧头，请核对域、驱动和 QoS。'
        exit 0 ;;
    check|build)
        command -v colcon >/dev/null || fail '环境缺少 colcon。'
        python3 -c 'import rclpy, rcl_interfaces.msg, sensor_msgs.msg, std_msgs.msg, yaml, setuptools'
        help_text=$(ros2 bag play --help)
        [[ $help_text == *--topics* && $help_text == *--remap* && $help_text == *--delay* ]] || fail '请检查 rosbag2 的话题筛选、重映射和延时参数。'
        for file in setup.py setup.cfg package.xml resource/$pkg \
                "$pkg"/{__init__.py,core.py,stream.py,calibration.py,node.py,offline.py,viewer.html}; do
            [[ -f "$src/$file" ]] || fail "缺少源码文件 $file"
        done
        printf '环境和源码检查通过。工作区 %s，在线域 %s，输入 %s，输出 %s\n' "$ws" "$live" "$scan" "$sectors"
        [[ $action == build ]] || exit 0
        for dir in "$ws" "$ws"/{build,install,log}; do
            [[ ! -L $dir ]] || fail "拒绝写入符号链接 $dir"
        done
        mkdir -p -- "$ws"
        cd -- "$ws"
        exec colcon build --base-paths "$src" --packages-select "$pkg" ;;
    record) exec ros2 bag record -o "$bag" "$scan" "$sectors" ;;
    listen) exec ros2 topic echo "$sectors" std_msgs/msg/String --full-length ;;
    listen-replay) exec ros2 topic echo /lk_replay/sectors std_msgs/msg/String --full-length ;;
esac

[[ -r $ws/install/local_setup.bash ]] || fail '请先运行 bash run.sh build。'
cd -- "$ws"
source "$ws/install/local_setup.bash"
prefix="$ws/install/$pkg"
[[ $(ros2 pkg prefix "$pkg") == "$prefix" ]] || fail '包路径不匹配，请检查本工作区的编译结果。'
set -u
yaw=${LK_YAW_DEG:-0.0}
[[ $yaw =~ ^-?[0-9]+([.][0-9]+)?$ ]] || fail 'LK_YAW_DEG 需要十进制角度。'
[[ $yaw == *.* ]] || yaw+=.0
age=${LK_MAX_AGE_MS:-1000}
timeout=${LK_TIMEOUT_MS:-500}
[[ $age =~ ^[1-9][0-9]*$ && $timeout =~ ^[1-9][0-9]*$ ]] || fail '毫秒参数必须是正整数。'
args=(--ros-args -p "yaw_deg:=$yaw" -p "max_age_ms:=$age" -p "timeout_ms:=$timeout")
if [[ $action == start ]]; then
    exec ros2 run "$pkg" sectors "${args[@]}" -p replay:=false \
        -r "/scan_raw:=$scan" -r "/patrol/sectors:=$sectors"
fi

# 直接运行已安装的节点，便于精确回收本次创建的进程。播放器保留终端输入。
[[ $action == replay ]] || fail '意外的回放请求。'
exec python3 -c "$(cat <<'PY'
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
import yaml

bag, topic, node, *args = sys.argv[1:]
metadata = yaml.safe_load((Path(bag) / "metadata.yaml").read_text(encoding="utf-8"))
entries = metadata["rosbag2_bagfile_information"]["topics_with_message_count"]
matches = [e for e in entries if e["topic_metadata"]["name"] == topic]
if (len(matches) != 1 or matches[0]["topic_metadata"]["type"] != "sensor_msgs/msg/LaserScan"
        or matches[0]["message_count"] <= 0):
    sys.exit(f"包中缺少唯一且非空的 LaserScan 输入 {topic}，拒绝播放。")

rclpy.init(args=[])
probe = rclpy.create_node(f"_lk_probe_{os.getpid()}", enable_rosout=False)
children = []
try:
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        rclpy.spin_once(probe, timeout_sec=0.1)
        if any(n != probe.get_name() for n in probe.get_node_names()):
            sys.exit("回放域已被使用，请选另一个 LK_REPLAY_DOMAIN。")
    worker = subprocess.Popen([node, *args, "-p", "replay:=true"], start_new_session=True)
    children.append(worker)
    deadline = time.monotonic() + 10
    while not probe.count_subscribers("/lk_replay/raw"):
        if worker.poll() is not None or time.monotonic() > deadline:
            sys.exit("回放节点未就绪，未播放。")
        rclpy.spin_once(probe, timeout_sec=0.1)
    player = subprocess.Popen(["ros2", "bag", "play", bag, "--topics", topic,
                               "--remap", f"{topic}:=/lk_replay/raw", "--delay", "3"])
    children.append(player)
    while player.poll() is None:
        if worker.poll() is not None:
            sys.exit("回放节点已退出，停止播放。")
        time.sleep(0.1)
    sys.exit(player.returncode)
except KeyboardInterrupt:
    sys.exit(130)
finally:
    for child in reversed(children):
        if child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
    probe.destroy_node()
    rclpy.try_shutdown()
PY
)" "$bag" "$scan" "$prefix/lib/$pkg/sectors" "${args[@]}"
