# LK 巡逻地图使用说明

## Windows 回放

在本包根目录使用 Python 3.10 以上运行，输出到新目录。

```powershell
& 'D:\Anaconda3\envs\lk\python.exe' -B -X utf8 -m lk_lidar_v2.mapping.replay ..\..\records.zip --out results/map_new --radius 0.10
```

双击输出目录的 index.html，首次显示全程结果，点击播放从起点开始。滚轮缩放，拖动平移。metrics.json 是末帧统计。0.10 m 是暂估足迹半径，实测后更换。只计算真实自动模式在已知空闲格上的足迹。旧 72 格雷达数据只能近似投影。里程计漂移、稀疏射线和墙后未知会影响比例。

12 月 21 日样本有 1807 帧，其中 2 帧时间未匹配。预览估算已巡 0.6475 ㎡，已探明未巡 44.05 ㎡。两项都不能用作整间教室的测量结果。

## Windows 一键启动实时巡逻地图

1. 与组长确认允许在当前巡逻会话中启动建图。由组长先启动雷达、底盘里程计、TF 和总控。关闭个人遥控建图，避免重复占用 `/lk_map`。本入口会直接尝试连接小车，离线看记录请使用上面的回放。
2. 电脑连上小车网络后，双击 `lk_lidar_v2/一键启动巡逻地图.cmd`。如果 SSH 提示密码，在启动窗口输入。程序会检查 `/scan_raw` 与 `/patrol/status` 是否各有一个正确类型的发布者。发现已有建图服务、缺少发布者或本地端口被占用时，按终端提示处理。
3. 启动后浏览器会打开 [本机巡逻地图](http://127.0.0.1:8765/)。若浏览器没有弹出，手动打开该地址。第一张地图需要等待雷达和定位。若只看到等待提示，检查启动窗口日志与 odom → base_footprint → 雷达坐标系的 TF。自主足迹还要求总控状态与车姿时间匹配。
4. 结束时在启动窗口按 Ctrl+C。关浏览器标签页不会退出建图。连接正常关闭时车端退出本次临时节点，心跳丢失约 15 秒也会尝试退出。若总控频率下降，请立即关闭展示并与组长核查。

电脑需要 Python 3.10+ 和 Windows OpenSSH。首次使用须提前核验并保存小车的 SSH 主机密钥，脚本不会绕过校验。目标为 `pi@192.168.149.1` 的 `MentorPi` 容器，使用 `ubuntu` 用户和 `~/init_env.sh`，需要 ROS 2 Humble、Python 消息依赖及 slam_toolbox。仅向临时目录传送指定的地图模块和配置，复用已有 ROS 环境，不安装软件、不改厂商配置、不启动底盘、雷达、巡逻或速度发布者。

一键入口通过 SSH 接收压缩快照，网页只监听电脑本机 8765 端口，无需另开转发或在车端编译本包。已有的 ROS launch 方式见下节，两种方式选一种。实车的 SSH 登录、容器环境、TF、地图精度、运行负载与退出清理仍待联调。

## ROS 2 Humble 实时建图与查看（本地模拟通过，实车待测）

实时链路只做只读展示，不发布任何运动指令：lk_mapping.launch.py 同时启动 map_view 和 slam_toolbox 的异步建图节点，后者按 config/lk_mapping.yaml 读 /scan_raw、发布 /lk_map/grid（OccupancyGrid）和 /lk_map/pose。map_view 的网页每秒请求一次 /snapshot，所以跑车时保持网页开着就能看地图更新。

map_view 会读团队接口的 /patrol/status JSON：t_ns、mode（IDLE/MANUAL/AUTO/ESTOP/FAULT，大小写都接受）、epoch、dry_run。团队接口没有 source 字段时按 live 处理；dry_run=true 的静态调试消息只显示地图，不计入“自主已巡逻”足迹。旧记录的 source/state 字段也兼容。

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

打开 http://127.0.0.1:8765/ 。默认只监听容器的 127.0.0.1，电脑端用 SSH 的 -L 8765:127.0.0.1:8765 转发即可；如果要在电脑免转发直连，可在独立域启动时加 web_host:=0.0.0.0 web_port:=8765，并在同一热点打开 http://192.168.149.1:8765/（页面只读、无鉴权，只在组内热点用）。没有底图先查 odom 到 base_footprint 再到激光帧的 TF，核对 /lk_map/grid 与 /lk_map/pose 的发布者和帧名。若位姿没有发布，先查安装版是否支持 pose。缺状态或时钟不匹配只展示地图，不计自动覆盖。录包结束后重新启动本模块再回放。

上车前在独立域验证参数生效、没有额外 TF 广播。实车另开已接入原车 ROS 环境的终端，核实 /scan_raw 和 /patrol/status 只有一个发布者、没有同名 SLAM 节点，按组长安排用 use_sim_time:=false 启动本 launch。不要重复启动 sectors 或商家全套 launch。用 Ctrl+C 退出本 launch。发现原控制频率下降、急停异常或冲突时立即停用展示模块。

可选超声只支持已核实的 sensor_msgs/msg/Range，默认关闭。单独测试时先停本 launch，在已有独立地图源时运行 ros2 run lk_lidar_v2 map_view --ros-args -p sonar_topic:=/已确认话题 -p radius:=0.10 。超声只显示近距读数，须验证刷新频率和有效量程，不参与避障或栅格计算。

在线版每秒重新计算一次快照；网页的“刷新”时间是收到快照的本机时间。定位大幅跳变或超过 20000 点时分段并隐藏整场比例。不能恢复回环校正后的完整历史。

本地已通过 mapping 的 8 个单测（含团队 status 字段归一化、dry_run 不计自主足迹、HTTP / 与 /snapshot）；DDS、slam_toolbox 实际运行、TF、车端负载、时间同步、录包和超声接口仍待实车验证。
