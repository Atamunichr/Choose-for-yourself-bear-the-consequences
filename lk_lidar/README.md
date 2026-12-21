# 题目五 · LK 雷达测距

工作目录为个人 main 下的 lk_lidar。仅观测，复用已有 MS200 驱动。请保留同级 S01_lidar 和 patrol_interfaces 作为回归基准。

## 本机复现

需要 Python 3、PyYAML。绘图另需 matplotlib。Windows 本机可将 python 换为 D:\Anaconda3\python.exe。在本目录执行，使用全新的图名前缀。

```text
python -m unittest -v
python -m lk_lidar.offline ../S01_lidar/front_near.txt ../S01_lidar/front_far.txt --plot scan
```

标准输出每行一个 JSON，诊断走 stderr。文件按时间升序提供，支持 ROS 2 完整 echo YAML 多帧，截断文件请重新采集。单次运行从 1 编号。两帧相隔 55.08 秒，只验证计算，不用于帧率评估。图上车头朝上、左侧为正，红点是分区最近点，绿色是标定窗口。

## 静态标定

车保持静止。空场先拍背景，检查固定近点。沿前、左前、左、左后、后、右后、右、右前依次放置高于扫描面的纸箱。以雷达中心为原点，每隔 45° 检查对应最近点角度。偏航修正取已知方位减观测方位，用多个方向交叉检查。若左右镜像先查坐标系。用 --yaw 传入修正角，车端用 LK_YAW（例如 2.0）。每区含起点、不含终点，前区为 [-22.5°,22.5°)。

每个方向每个距离单独录一组，建议卷尺量到纸箱面 0.30、0.60、0.90 米，各至少 30 帧。容器内用 ros2 topic echo /scan_raw --full-length 将连续输出重定向至新文件，在完整帧处结束。例：

```text
python -m lk_lidar.offline left060.txt --target 90 --truth 0.60 --yaw 0
```

记录有数据帧数、每帧目标 ±5° 中位数、这些中位数的总体标准差与其中位值相对尺量的绝对误差。近远样本窗口约 0.587、0.902 米，前三区最近约 0.095、0.110 米，分别排查 −8.31° 和 +49.34°。不据此屏蔽近点。标定统计不写入团队消息。

## 容器部署

宿主机先 docker ps 确认容器。以 ubuntu 附加到运行中的 MentorPi 容器，使用 Bash。只把本包传到新的 ~/lk_ws/lk_lidar 文件夹，勿放进厂家 ros2_ws。确认 ~/init_env.sh 是已核对的课程脚本，使用 LF，必要时指定 LK_ENV 指向单独的 LF 副本。不要覆盖原件。需要已有 ROS 2 环境、colcon、rosbag2、rclpy、sensor_msgs、std_msgs 和 python3-yaml。参考 Humble，版本以容器为准。

```bash
cd ~/lk_ws/lk_lidar
bash run.sh check
bash run.sh build
bash run.sh start
```

首次 start 会自动编译，更新源码后显式 build。每个新终端回到该目录。check 核对用户、环境、节点、话题、发布者和 QoS。无输入时检查现有驱动和 ROS_DOMAIN_ID，不重复启动驱动。另开加载了环境的 Bash，用 ros2 topic hz /scan_raw 和 ros2 topic echo /patrol/sectors --once 核验。Ctrl+C 结束自己启动的进程。

- LK_INPUT 默认 /scan_raw，LaserScan，BEST_EFFORT 深度 1。LK_OUTPUT 默认 /patrol/sectors，可靠、易失、深度 1。每个 String.data 装一条 JSON，依次提供 scan_id、t_ns、dirs、d_m、valid、n。重启后接收方重新建立帧号基准。
- 原始首束时间戳，实时容许与 ROS 时钟偏差 LK_MAX_AGE_MS 默认 1000 毫秒，仅用于诊断和拒收异常帧。若提示时钟不一致，检查驱动时间源。无新帧不重发。无有效点为 null、false、0。全缺测消息仍发送并报警。
- 每秒报告从启动至今收到的回调频率、至少一方向有效的帧率、距最近接纳帧时间、最大间隔、拒收数和全缺测数。断流提示阈值 1 秒。总控独立判定超时与缺测，另测系统主循环是否达到 5 Hz。

## 录像与隔离回放

录制只选两个观测话题，使用不存在的新路径。Ctrl+C 收尾。加载 ROS 环境后用 ros2 bag info 核对录包。

```bash
bash run.sh record "$HOME/lk_s01_01"
ros2 bag info "$HOME/lk_s01_01"
```

先确认域 71 未被占用且与实车隔离。分别在两个终端执行下列两行，先启动监听，再播放。每次重播重启监听端，避免旧时间戳被拒。

```bash
LK_TEST_DOMAIN=71 bash run.sh listen
LK_TEST_DOMAIN=71 bash run.sh replay "$HOME/lk_s01_01"
```

只回放原始扫描到 /lk_replay/raw，结果在同域 /lk_replay/sectors。回放允许历史采集时间，仍检查顺序。按 t_ns 对齐已录结果，核对距离、点数及丢帧，不将回放连接在线总控。

## 设计参考

- [Hiwonder M1](https://github.com/Hiwonder/MentorPi-ROS/blob/ce87d366499708691af16848f8d0a3ebbd1b4d2c/app/app/lidar_controller.py#L74-L79) 订阅配置，[LaserScan](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/LaserScan.msg) 时间与量程。
- [laser_filters](https://github.com/ros-perception/laser_filters/blob/ros2/include/laser_filters/sector_filter.h) 跨零角度，[reiniscimurs](https://github.com/reiniscimurs/DRL-robot-navigation/blob/main/TD3/velodyne_env.py#L137-L148) 分区最小值。本包使用全周八区，显式保留缺测状态。
- [rosbag2](https://github.com/ros2/rosbag2/blob/humble/ros2bag/ros2bag/verb/play.py) 话题筛选和重映射，[Matzefritz](https://github.com/Matzefritz/HiWonder_MentorPi#test-the-lidar) 实车检查思路。
