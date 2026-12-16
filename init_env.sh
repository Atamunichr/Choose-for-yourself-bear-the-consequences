#!/bin/bash
source ~/third_party_ros2/third_party_ws/install/setup.bash
source ~/ros2_ws/install/setup.bash

export MACHINE_TYPE=MentorPi_Mecanum
export LIDAR_TYPE=MS200
export DEPTH_CAMERA_TYPE=usb_cam
export need_compile=False
# 关颜色！这是 MobaXterm 卡死的主因
export RCUTILS_COLORIZED_OUTPUT=0
# 日志走 stdout，别乱 stderr
export RCUTILS_LOGGING_USE_STDOUT=1
export RCUTILS_CONSOLE_OUTPUT_FORMAT='[{severity}] {message}'
# 单机环境，不用 domain 隔离
# ROS_DOMAIN_ID 不写，默认就是 0


echo "=================================="
echo " ROS2 environment loaded"
echo " ROS_DISTRO   = $ROS_DISTRO"
echo " MACHINE_TYPE = $MACHINE_TYPE"
echo " LIDAR_TYPE = $LIDAR_TYPE"
echo " DEPTH_CAMERA_TYPE = $DEPTH_CAMERA_TYPE"
echo " need_compile = $need_compile"
echo "=================================="