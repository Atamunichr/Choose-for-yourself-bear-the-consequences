# MentorPi M1 麦轮小车：网页手动遥控

这是给你练手的小工具：电脑浏览器上两个**可拖动的虚拟摇杆**，加上键盘和 Xbox 手柄，控制 MentorPi M1（麦轮）前进/后退、原地左右转、左移/右移。

> 当前状态：代码的离线测试和浏览器测试做了；**还没有上真车跑过**（写代码时小车在充电、不在线）。第一次上车请把车轮架空，人在旁边，随时能按急停。

## 文件

| 文件 | 作用 |
|---|---|
| `teleop_web.py` | Python 后端：HTTP 页面 + JSON 接口 + ROS 2 节点（发 Twist 到 `/controller/cmd_vel`） |
| `teleop.html` | 网页：双虚拟摇杆、键盘、手柄切换、急停、离线仿真画布 |
| `test_teleop_web.py` | 离线单元测试（不需要 ROS / 不需要小车） |
| `README.md` | 本文件 |

只用 Python 标准库 + ROS 2 自带库，不需要 pip 安装东西。

## 控制映射

| 输入 | 动作 | Twist |
|---|---|---|
| 左摇杆 上/下 | 前进 / 后退 | `linear.x = ±0.10 * 幅度` |
| 左摇杆 左/右 | 原地左转 / 右转 | `angular.z = ±0.50 * 幅度` |
| 右摇杆 左/右 | 左移 / 右移（麦轮） | `linear.y = ±0.10 * 幅度` |
| 键盘 `W/S` | 前进 / 后退 | 同上 |
| 键盘 `A/D` | 原地左转 / 右转 | 同上 |
| 键盘 `←/→` | 左移 / 右移 | 同上 |
| `Space` / 页面急停按钮 | 急停（锁存） | 全 0 |
| 手柄左摇杆 | 同左摇杆 | 同上 |
| 手柄右摇杆（只用左右） | 同右摇杆 | 同上 |
| 手柄 `Y` / `X` | 急停（锁存）/ 解除急停 | — |

- 默认值在 `teleop_web.py` 顶部：`MAX_LINEAR = 0.10`（m/s）、`MAX_ANGULAR = 0.50`（rad/s）、`COMMAND_TIMEOUT = 0.5`（s）。
- 一次只执行一个动作：摇杆斜推取更大的那个轴；同时按多个键、同时推两个摇杆、同时使用键盘和摇杆都会变成停车。
- 按住才动，松开即停；摇杆回中即停；超出死区才开始动。
- 死区：屏上摇杆/键盘 0.10，手柄 0.18。
- 安全兜底：页面每 50ms POST 一次当前指令；超过 0.5s 没收到新指令，后端自动发全 0。页面失焦/隐藏/关闭会立即发 stop。急停锁存后要按“解除急停”或手柄 `X` 才能再动。

## 先在电脑上试（不需要小车、不需要 ROS）

在 Windows 的 PowerShell 里：

```powershell
cd D:\Learning\嵌入式\liangkai\teleop
python teleop_web.py --dry-run --bind 127.0.0.1
```

然后浏览器打开：

- 控制页：<http://127.0.0.1:8000/>
- **离线仿真页**：<http://127.0.0.1:8000/sim>（或点击控制页右上角“打开离线仿真器 →”）

`--dry-run` 不连接 ROS，`/api/cmd` 只改变内存里的状态。
**仿真在浏览器本地积分，不发 `/api/cmd` 给真车**；它只示意运动学（`vx,vy,wz` 积分成 x/y/朝向），没有摩擦、打滑模型。

仿真里：地图 3m×3m，车头初始朝上（朝向 90°）；用键盘或摇杆都能推；点“复位”回到中心。上面 `x/y` 是**世界坐标**，向右/向上为正，不是车体坐标。

如果 `8000` 端口被占用，加 `--port 8001`，地址里的端口也改成 8001。

## 上真车

前提：电脑连着 `HW-5400756E` 热点（或连到车能访问的网络），能 `ssh pi@192.168.149.1`。

1. 把 `teleop` 文件夹传到树莓派（在仓库根目录的 PowerShell）：

   ```powershell
   scp -r .\teleop pi@192.168.149.1:/home/pi/
   ```

2. 在树莓派宿主机把它复制进容器，并进入容器：

   ```bash
   docker cp /home/pi/teleop MentorPi:/home/ubuntu/teleop
   docker exec -it -u ubuntu MentorPi bash
   source ~/init_env.sh
   ```

3. 按讲座 4.4.2 的步骤，确认底盘控制节点正在运行（手机 APP 的控制服务如果也在占 `/controller/cmd_vel`，要先停掉），例如在已 source 好的 ROS 2 终端：

   ```bash
   ros2 topic info /controller/cmd_vel    # 看有没有订阅者
   # 按厂家教程：~/.stop_ros.sh 后 ros2 launch controller controller.launch.py
   ```

   这一步在真车上先确认，别重复启动一套驱动。

4. 在容器的终端运行（还是用 ubuntu 用户）：

   ```bash
   python3 ~/teleop/teleop_web.py
   ```

   然后在电脑浏览器打开：<http://192.168.149.1:8000/>

   如果打不开：先看是不是容器网络不是 host、或者防火墙。可在宿主机查
   `docker inspect --format '{{.HostConfig.NetworkMode}}' MentorPi`；这一步等真车上再确认。

5. 结束：终端 `Ctrl+C`（节点退出前还会补发一次全 0）。急停按钮/空格随时可用；第一次测试请**架空车轮**。

## 手柄

- 先用 **Edge** 打开页面（同一台电脑实测：Xbox 蓝牙手柄在 Edge 的 `navigator.getGamepads()` 里正常出现；Chrome 159 在这台电脑上返回空，换 Edge 即可）。
- 页面顶部“控制器”点 **游戏手柄**，会显示「已检测到：…」。如果还没显示：推一下手柄摇杆或按一下任意键，再重新点一次。
- Xbox 标准布局：Y = 急停锁存，X = 解除急停。
- 浏览器的手柄 API 要求页面处于**安全上下文**（`localhost` 或 HTTPS）。如果通过局域网 IP 的 HTTP 页面 Edge 也不给手柄，可以用 SSH 端口转发后在电脑打开 `http://localhost:8000/`，例如：

  ```powershell
  ssh -N -L 8000:127.0.0.1:8000 pi@192.168.149.1
  ```

  然后浏览器开 <http://localhost:8000/>。这条隧道也要确认真车上能连到容器端口。

## 测试

```powershell
cd D:\Learning\嵌入式\liangkai\teleop
python -m unittest -v
```

测试覆盖：六个方向的 Twist 数值与正负号、幅度上下限、看门狗超时、HTTP 页面/`/api/cmd`/`/api/stop`/400/404。
浏览器里已离线验证：W/S/A/D、方向键左右、鼠标拖左右摇杆、松手归零、多键停车；用假手柄数据验证过手柄模式；`/sim` 里前进、转向、平移和复位的数值变化（这些不由单元测试覆盖）。
