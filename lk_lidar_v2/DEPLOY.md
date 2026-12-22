# MentorPi 容器部署与回放

**与组长整合版一起使用时**，启动前用 `bash run.sh preflight`，整合版已运行时用 `bash run.sh monitor`。这两个命令从源码运行，不需要启动本包的测距发布节点。整合版自行发布八方向消息，请勿同时运行下文的 `start`。详见 [只读检查与诊断](FIELD.md)。

在树莓派宿主机用 `docker ps` 确认课程容器，按课程方式进入该容器的 Bash。核对 `whoami`、`echo "$HOME"` 和 `~/init_env.sh`，确认是课程给的环境脚本。将源码目录 `lk_lidar_v2` 放在容器内的 `~/lk_lidar_v2`，进入能看到 `run.sh` 的这一层。无需传输电脑上的 `results`、录包或测试依赖。

保留容器原有的在线 `ROS_DOMAIN_ID`，未设置时按 0 处理。每个命令都在子进程读取 `~/init_env.sh`，自动过滤其行尾 CR。请勿 `source run.sh`。脚本不改厂家工作区，不启动驱动，也不向底盘发送指令。

## 编译与观察

需要 ROS 2 Humble、Python 3.10、PyYAML、colcon、rosbag2 和现有的厂家环境。先运行以下命令。

```bash
bash run.sh check
bash run.sh probe
bash run.sh build
bash run.sh start
```

`check` 仅检查环境、依赖、源码和播放器参数。`probe` 在现场列出节点和话题、查询输入端 QoS 和类型、等待首帧头信息（最多 10 秒）。请核对只有一个雷达发布者，记录坐标系和采集时间。无车可跳过 probe。`build` 只选择本包，在专用的 `~/lk_lidar_v2_ws` 下生成 `build`、`install`、`log`。请预留这个目录给本项目，源码放在它外面。每次改过源码都要重新编译。

`start` 启动一个 `sectors` 进程，默认订阅 `/scan_raw`（`sensor_msgs/msg/LaserScan`），发布 `/patrol/sectors`（`std_msgs/msg/String`）。请先确认现场已有雷达数据源，并避免同时运行第二个在线扇区发布者。另开同一容器的终端，进入同一源码目录。

```bash
bash run.sh listen
```

正常时，`data` 中可看到含 `scan_id` 和 `t_ns` 的 JSON。出现 `raw_timeout` 时检查输入话题、在线域和已有雷达数据源。出现 `stale` 或 `future` 时检查采集时间戳与系统时间。每个终端用 Ctrl+C 停止本次命令。

| 环境变量 | 默认值 | 含义 |
|---|---|---|
| `LK_SCAN_TOPIC` | `/scan_raw` | 在线输入、录包输入和包内要回放的唯一输入 |
| `LK_SECTORS_TOPIC` | `/patrol/sectors` | 在线输出、监听及录包输出 |
| `LK_YAW_DEG` | `0.0` | 角度修正，单位为度。仅使用实际标定结果 |
| `LK_MAX_AGE_MS` | `1000` | 在线采集时间与本机时钟允许的最大偏差，正整数毫秒 |
| `LK_TIMEOUT_MS` | `500` | 数据超时告警阈值，正整数毫秒 |

话题需使用绝对名称。若现场确认雷达话题为 `/lidar/scan`，可用 `LK_SCAN_TOPIC=/lidar/scan bash run.sh start`。录包及回放时要使用同一个输入名，修改在线输出时也须同步调整监听与录包终端。

## 录包

保持在线节点运行，在另一终端执行以下示例。目录名含空格时保留双引号。父目录必须可写，目标目录必须尚不存在。

```bash
bash run.sh record "$HOME/lk trial 01"
```

只录制配置的输入和输出两个话题。等有足够数据后按 Ctrl+C，等待录制器写完 `metadata.yaml`。回放需要整个目录。可把目录拷回电脑，按 [README 中的录包核对方法](README.md#在电脑上核对录包) 对照两路数据。

## 隔离回放

选择一个空闲且与实车不同的 1 至 99 号域。下例假设 67 空闲。保持在线环境原样，单独传 `LK_REPLAY_DOMAIN`。请勿把终端的 `ROS_DOMAIN_ID` 改成回放域。

```bash
LK_REPLAY_DOMAIN=67 bash run.sh replay "$HOME/lk trial 01"
```

脚本在本机回放域设置 `ROS_LOCALHOST_ONLY=1`，检查包内输入类型、消息数量和域内已发现节点。探测约 2 秒，发现占用就退出。探测不能保证发现离线、尚未完成发现或随后加入的节点，请为回放单独预留一个域。

等终端出现 `replay=True` 后，再在同一容器另一终端运行以下命令。提前启动监听会让空闲域检查失败。

```bash
LK_REPLAY_DOMAIN=67 bash run.sh listen-replay
```

只播放选中的 LaserScan 输入并映射到 `/lk_replay/raw`，节点重新计算并发布到 `/lk_replay/sectors`。包里的原输出和其他话题均不播放。回放忽略历史时间戳与当前墙钟的偏差，保留帧顺序检查。短包可能在监听建立前已经结束。播放结束或中断时只清理本次启动的节点和播放器，单独的监听终端请按 Ctrl+C 停止后再重放。

## 文件与验证

- Windows 传输后若出现 `$'\\r'` 或 `pipefail` 报错，请把本包的 `run.sh` 另存为 UTF-8、LF 行尾。无需修改 `~/init_env.sh`。
- `setup.py` 提供 `sectors`、`offline`、`align` 三个入口，并将 `viewer.html` 随包安装。离线分析可直接从源码目录执行 `python3 -m lk_lidar_v2.offline --help`。
- 可从源码目录运行 `python3 -m unittest discover -s tests -p test_deploy.py -v`。命令测试替换了 ROS 和 colcon，尚未在 MentorPi 容器内编译或实际录放，也未连接实车。回放为发现订阅者预留 3 秒，不能保证无丢帧。
