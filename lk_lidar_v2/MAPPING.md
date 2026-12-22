# LK 巡逻地图使用说明

## Windows 回放

在本包根目录使用 Python 3.10 以上运行，输出到新目录。

```powershell
& 'D:\Anaconda3\envs\lk\python.exe' -B -X utf8 -m lk_lidar_v2.mapping.replay ..\..\records.zip --out results/map_new --radius 0.10
```

双击输出目录的 index.html，首次显示全程结果，点击播放从起点开始。滚轮缩放，拖动平移。metrics.json 是末帧统计。0.10 m 是暂估足迹半径，实测后更换。只计算真实自动模式在已知空闲格上的足迹。旧 72 格雷达数据只能近似投影。里程计漂移、稀疏射线和墙后未知会影响比例。

12 月 21 日样本有 1807 帧，其中 2 帧时间未匹配。预览估算已巡 0.6475 ㎡，已探明未巡 44.05 ㎡。两项都不能用作整间教室的测量结果。

## ROS 2 Humble 联调（待实测）

只在独立测试工作空间中构建本包。确认已安装 slam_toolbox 和 ROS 依赖。在工作空间根目录执行以下命令。离线回放各终端都要选同一个未使用的域，避开实车。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select lk_lidar_v2
source install/setup.bash
export ROS_DOMAIN_ID=67 ROS_LOCALHOST_ONLY=1
ros2 node list
ros2 launch lk_lidar_v2 lk_mapping.launch.py use_sim_time:=true
```

在另一个同域终端用实际包目录替换 BAG。先确认有原始扫描、静态 TF、动态 TF 和总控状态，且没有其他同名发布者。只播放指定话题。

```bash
ros2 bag info BAG
ros2 bag play BAG --clock --topics /scan_raw /tf /tf_static /patrol/status
```

打开 http://127.0.0.1:8765/ 。远端通过 SSH 的 -L 8765:127.0.0.1:8765 转发，确保容器回环地址可达。没有底图先查 odom 到 base_footprint 再到激光帧的 TF，核对 /lk_map/grid 与 /lk_map/pose 的发布者和帧名。若位姿没有发布，先查安装版是否支持 pose。缺状态或时钟不匹配只展示地图，不计自动覆盖。录包结束后重新启动本模块再回放。

上车前在独立域验证参数生效、没有额外 TF 广播。实车另开已接入原车 ROS 环境的终端，核实 /scan_raw 和 /patrol/status 只有一个发布者、没有同名 SLAM 节点，按组长安排用 use_sim_time:=false 启动本 launch。不要重复启动 sectors 或商家全套 launch。用 Ctrl+C 退出本 launch。发现原控制频率下降、急停异常或冲突时立即停用展示模块。

可选超声只支持已核实的 sensor_msgs/msg/Range，默认关闭。单独测试时先停本 launch，在已有独立地图源时运行 ros2 run lk_lidar_v2 map_view --ros-args -p sonar_topic:=/已确认话题 -p radius:=0.10 。超声只显示近距读数，须验证刷新频率和有效量程，不参与避障或栅格计算。

在线版每秒重新计算一次快照。定位大幅跳变或超过 20000 点时分段并隐藏整场比例。不能恢复回环校正后的完整历史。尚未验证车端负载、时间同步、录包和超声接口。
