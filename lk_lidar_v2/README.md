# 题目五 · LK 雷达与部署 V2

**巡逻存档**　双击 [离线查看巡逻存档.cmd](离线查看巡逻存档.cmd) 可在电脑上查看、对比和导出已保存的地图，全程不连接小车。实时入口会每分钟自动存档，也可手动保存。可续建版本的恢复步骤见 [地图说明](MAPPING.md)。

**实时巡逻地图**　组长启动雷达与总控并确认可以建图后，在 Windows 双击本目录的 [一键启动巡逻地图.cmd](一键启动巡逻地图.cmd)。它会连接小车、检查话题、启动只读建图并打开网页。按 Ctrl+C 结束。离线时请使用回放，详见 [地图说明](MAPPING.md)。

用于 MentorPi M1 自主巡逻。LK 读取 MS200 扫描，向总控、巡逻和记录模块提供八方向最近距离。总控负责停车、超时保护和底盘输出。V2 用独立包名和工作区，保留了原团队接口。联调时只启动一个扇区发布者。

## 先看两帧实测结果

拿到压缩包后，解压并双击 `preview/viewer.html`。本地项目可打开 `results/verified/viewer.html`。图上方是车头，左侧是正角。点击表格里的“前”，把半径切到 0.3 m，查看右偏 8.31° 的红点。切到下一帧，再点“左前”，看左偏 49.34° 的红点。图中显示半径只改变视图，表格始终统计完整扫描。

| S01 样本 | 有效点数 | 正前 ±5° 的中位数 | 前、左前、右前三个方向中最近的点 |
|---|---:|---:|---:|
| 近 | 414 / 447 | 0.587 m，11 点 | 0.095 m，−8.31° |
| 远 | 411 / 447 | 0.902 m，9 点 | 0.110 m，+49.34° |

两次采样中，正前窗口的中位数相差 31.5 cm。两个近点都在这个窗口外，所以目标移远后，前方三区仍能测到近物。建议先移走纸箱采空场，再查近点是否随车体方向固定。保留原始回波，等实车排查。两帧间隔约 55.08 秒，缺少尺量真值和连续记录，无法据此判断误差或系统是否达到 5 Hz。

## 复盘整合版行驶记录

在本目录打开 PowerShell。用 Python 3.10 或更新版本运行下面的命令。复盘只用标准库，不需要 ROS 或 rosbags。

```powershell
python -B -X utf8 -m lk_lidar_v2.records ../../records.zip --out results/trial01
Start-Process .\results\trial01\viewer.html
```

把输入路径换成当次的 `records.zip`，也能直接读取带有 records 目录的整合版 ZIP。多场次用 `--session 场次目录名` 指定。每次选择一个新输出目录。默认只在本地保留记录和报告。

打开页面先看缺测限速，按左右箭头核对相邻控制周期。选“近点”后观察红点和前后几帧的距离变化。点击下方统计图选择角度，可定位下一次缺测、近点或远回波。页面显示的是速度指令和里程计轨迹。完整算法、文件说明和只读检查见 [行驶记录诊断说明](FIELD.md)。

## Windows 本机复现

在包含 `run.sh` 的目录打开 PowerShell。使用 Python 3.10 或更新版本和 PyYAML，本机可先运行 `conda activate lk`。将 [S01_lidar](../S01_lidar/) 和 [patrol_interfaces](../patrol_interfaces/) 保留在本包的上一级。下列命令只读取原始文件。

```powershell
python -m lk_lidar_v2.offline ../S01_lidar/front_near.txt ../S01_lidar/front_far.txt --expect ../S01_lidar/sectors_real.jsonl --out results/run01
python ../patrol_interfaces/contract.py sectors results/run01/sectors.jsonl
Start-Process .\results\run01\viewer.html
```

预期看到 `"reference_matched":true` 和 `通过  sectors  2 条`。再次运行请把输出目录改为新名称。输入须是按采集时间排列的完整 LaserScan YAML，帧间以 `---` 分隔。截断、重复字段、时间倒退或比对不一致时终止，不保留半份结果。

| 文件 | 用途 |
|---|---|
| `sectors.jsonl` | 每帧一行，交给团队接口检查或队友离线联调 |
| `diagnostics.jsonl` | 最近点原始角度与距离、异常点分类、目标窗口点数和中位数 |
| `summary.json` | 每个文件单独统计覆盖率、测距中位数和波动。给定真值后才计算误差 |
| `viewer.html` | 可离线交互的预览，默认前 100 帧。用 `--preview 0` 关闭，最多 500 帧。其他输出始终保留所有帧 |

## 车端联调

按 [部署与隔离回放](DEPLOY.md) 操作。将源码复制到容器中，依次运行 `bash run.sh check`、`bash run.sh probe`、`bash run.sh build`、`bash run.sh start`。另开终端运行 `bash run.sh listen`。首次部署请确认实际 ROS 版本、雷达发布者、话题、坐标系与车头方向。

- 默认输入 `/scan_raw` 为 LaserScan，尽力传输，队列深度 1。输出 `/patrol/sectors` 为可靠、易失、深度 1 的 String，每条 `data` 中放一个 JSON 对象。可通过 `LK_SCAN_TOPIC` 和 `LK_SECTORS_TOPIC` 改名。
- `scan_id` 每次启动从 1 开始，成功发布后递增，接收方重启联调时重建编号基准。`t_ns` 为首束采集时间的整数纳秒。字段以 [contract.py](../patrol_interfaces/contract.py) 为准。
- `dirs` 按前、左前、左、左后、后、右后、右、右前排列。正前区为 [−22.5°, +22.5°)，其他区按逆时针每 45° 划分。仅统计量程内有限正值。`d_m` 取最近距离，`valid` 表示是否有点，`n` 为点数。缺测写 `null / false / 0`。全缺测会明确发布并报警。
- 每秒观察 `raw_hz`、`published_hz`、`valid_hz`，依次统计收到的帧、成功发布的帧、至少一区有效的输出帧。最长间隔包含启动等待和当前断流。无新扫描时不会重发旧距离。重复、倒退、损坏或与本机时钟偏差超过默认 1000 ms 的帧会被拒收。默认 500 ms 触发断流提示，这两个值均可配。整车主循环由总控另行验收。

- **实时建图/查看**：见 [巡逻地图使用说明](MAPPING.md)。`ros2 launch lk_lidar_v2 lk_mapping.launch.py` 会启动只读的 `slam_toolbox` + `map_view`，网页 `http://127.0.0.1:8765/` 每 1 秒刷新。状态解析已按团队 `/patrol/status` 接口归一化；真实 DDS/车端运行仍待验证。

## 静态标定

车保持静止，用高于激光扫描面的纸箱，从雷达中心量取方位和距离。先录背景，再沿八方向逐一检查。以下偏角命令只用假设数据演示，每对数分别为车体已知角、雷达观测角。

```powershell
python -m lk_lidar_v2.calibration --pair 0 -3 --pair 90 87 --pair 180 177 --pair -90 -93
```

示例输出 +3°。实测至少覆盖三个不同扇区，默认最大残差超过 5° 时返回空值，需检查是否左右镜像、目标选错或存在遮挡。程序不会自动修改车端参数。确认后用 `--yaw` 或车端的 `LK_YAW_DEG` 传入修正值。

建议每个方向分别在 0.30、0.60 和 0.90 m 各采集至少 30 帧。将每个工况单独保存。可在已加载课程环境的容器终端运行 `ros2 topic echo /scan_raw sensor_msgs/msg/LaserScan --qos-reliability best_effort --full-length > left060.txt`，用新文件名，检查末帧完整后再分析。

```powershell
python -m lk_lidar_v2.offline left060.txt --target 90 --width 5 --truth 0.60 --out results/left060
```

`coverage` 是角窗内有有效点的帧占比。对每帧窗口中位数等权统计，总体标准差为 `std_m`，仅一帧时留空。`abs_bias_m` 是中位数与尺量的绝对差，`mae_m` 是逐帧绝对误差的平均值。标定统计独立于八区最近值。

## 在电脑上核对录包

将 `bash run.sh record` 得到的整个目录拷回来，保留 `metadata.yaml` 和数据文件。下例使用默认话题和 0° 偏角。若车端改过参数，请对应填写 `--source`、`--output`、`--yaw`。不需要启动 ROS、车端节点或播放器。

```powershell
# 本机已备好可选依赖。新解压的副本在首次使用时运行下一行
python -m pip install --target results/bag_tools rosbags==0.10.11
.\audit.cmd "D:\bags\trial01" --out results/trial01.json
```

按 `t_ns` 配对，允许从运行中途开始录制。核对帧号连续性，重新计算每个方向的距离、有效性和点数。报告给出两路条数、录制频率、最大间隔、配对数、差异字段和前 20 处问题。退出码 0 表示对上，1 表示发现异常，2 表示读取或参数错误。单边记录也可能由录制启停、节点拒收等造成。`recorder_delta_ms` 是记录器收到两路消息的时刻之差，不能直接当作处理耗时。

## 测试和参考

运行 `python -B -m unittest discover -s tests -v`。测试使用两份原始记录和独立向量算法生成的 768 帧对照。部署命令测试需要 Bash。包含录包依赖时可用 `python -B -c "import sys,unittest; sys.path.insert(0,'results/bag_tools'); unittest.main(module=None,argv=['test','discover','-s','tests'])"` 运行完整套件。录包往返测试将 S01 两帧重新封装为 SQLite3，写入时间差由测试构造。ROS 节点和容器命令测试使用替身，实际 DDS 通信、容器编译、车端录放和现场标定仍待验证。

- 独立项目参考了 [reiniscimurs 的按角度取最近点](https://github.com/reiniscimurs/DRL-robot-navigation/blob/main/TD3/velodyne_env.py#L137-L148)、[PythonRobotics 的激光点绘图](https://github.com/AtsushiSakai/PythonRobotics/blob/master/Mapping/lidar_to_grid_map/lidar_to_grid_map.py#L207-L222) 和 [Matzefritz 的同款车雷达检查](https://github.com/Matzefritz/HiWonder_MentorPi#test-the-lidar)。本包保留团队的全周八区与缺测规则。
- 设备和接口依据包括 [Hiwonder 订阅示例](https://github.com/Hiwonder/MentorPi-ROS/blob/ce87d366499708691af16848f8d0a3ebbd1b4d2c/app/app/lidar_controller.py#L74-L79)、[LaserScan 定义](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/LaserScan.msg)、[角度区间处理](https://github.com/ros-perception/laser_filters/blob/ros2/include/laser_filters/sector_filter.h#L83-L111)。
- 录放参数见 [rosbag2 播放入口](https://github.com/ros2/rosbag2/blob/humble/ros2bag/ros2bag/verb/play.py)。电脑端使用 [Rosbags 的读取接口](https://ternaris.gitlab.io/rosbags/topics/rosbag2.html) 和 [Humble 类型定义](https://ternaris.gitlab.io/rosbags/topics/typesys.html)。
