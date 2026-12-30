# 4023 尾座无人机参数移植与 ADRC 起飞悬停

2026-12-30 在本机 ROS 2 Jazzy、PX4 SITL 和 Gazebo Harmonic 上验证。采用 `/home/zr/Tailsitter-control` 的 `ADRC` 分支提交 `b8958b9b0ab3987dde1fd809b4c22b83d935ac5c`。默认 ADRC 为**位置外环 100 Hz，姿态内环 400 Hz**。源工程常规数值仿真默认 500/500 Hz，此处使用其多速率实验中的 100/400 Hz 组合。所有解锁与指令只针对隔离运行的本地仿真实例，未刷写或连接实机。

[控制器与启动说明](../../src/phoenix_tailsitter_control/README.md) · [机体与坐标说明](../../../Tools/simulation/gz/models/phoenixdrone_alpha/README.md) · [统计与数据质量](summary.json) · [闭环频率图](timing.png) · [参数对照](source_check.json)

## 使用与切换

工程已经构建。在新终端中运行以下命令即可打开图形界面，默认关闭输出。启动入口本身不解锁。

```bash
cd /home/zr/PX4-PhoenixDrone-ROS2/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch phoenix_tailsitter_control tailsitter_adrc_takeoff.launch.py \
  airframe:=tailsitter profile:=baro headless:=false
```

每次先结束上一轮仿真。切换依靠启动参数，保留所有原文件。使用相同种子时也可能受实时调度和估计器初始状态影响。

| 参数 | 作用 |
|---|---|
| `airframe:=tailsitter`（默认） | 1.257 kg 新机体、分轴增益、1885 rad/s、±0.65 rad、新碰撞体与通道量程 |
| `airframe:=legacy` | 旧 CATIA 外形、盒式支撑、原动力学与控制器，外环 100 Hz、内环 200 Hz |
| `attitude_rate_hz:=200` | 只把新机内环降到 200 Hz，仍使用新机参数、500 Hz 姿态与角速度反馈 |
| `profile:=baro` | 本报告主对照使用的短时抬升参考和气压计高度估计 |
| `profile:=baseline`（默认） | 原五次参考曲线与 GPS 高度估计。省略 profile 即采用此项 |

每轮使用独立的 PX4 工作目录与模型链接。控制端参数见 [ADRCConfig](../../src/phoenix_tailsitter_control/phoenix_tailsitter_control/adrc_control.py) 和 [TailsitterConfig](../../src/phoenix_tailsitter_control/phoenix_tailsitter_control/config.py)。机体参数、坐标与限制值已成套接入，未把源工程的加风或故障注入设为默认工况。原 4022 独立保留。

## 外形与地面接触

| Gazebo 相机实拍 | 同一视角的碰撞几何着色预览 |
|---|---|
| ![CATIA 7×5](aircraft.png) | ![23 个碰撞体](collisions.png) |

青色为机身与机翼，蓝色为舵面，紫色为桨盘，橙色和红色为尾撑与接地面。右图在临时测试世界中直接复制 23 个碰撞几何作为可视件生成。实际模型中没有这些附加显示件、相机或测试探针。

- 5 个原始 DAE 保持不变，桨轴间距 346 mm。两处接地面约 17 × 10 mm。直立静置 4.2 s 仅 `dorsal_foot` 和 `ventral_foot` 触地。向两侧放倒以及倒置时，先触地的分别是左右翼尖、机鼻。见[接触记录](contacts.json)。
- 按源工程舵臂公式中的 198 mm 站位推算重心，假定位于中线和推力轴平面。重心高 243.9581 mm，IMU 放在此处。旋翼各 5 g、舵面载体各 1 g 为建模分配。空速计 15 g 与活动部件均已从基体质量和惯量中扣除。中立位整机质量与含交叉项的惯量已独立复算。桨盘按扫掠包络建模，未模拟撞击损伤。重心位置及各部件质量仍需实物复核。

## 三组配对试验

每组均使用相同的三个种子 52212、52213、52214，接管后 0–5 s 升高 1 m，5–30 s 定点悬停。以接管前 0.5 s 的平均位置为起点。真值由 Gazebo 位姿和各机型的 IMU 安装点换算得到，避免直接比较不同的模型原点。倾角是推力轴和世界竖直方向的夹角。水平偏移为相对起点的水平距离。先计算每轮统计量，再对三轮取平均。

| 机体与内环 | 起飞峰值倾角 | 起飞最大水平偏移 | 悬停水平 RMS | 悬停高度 RMSE | 悬停平均倾角 |
|---|---:|---:|---:|---:|---:|
| 原机 200 Hz | 23.09° | 11.70 cm | 10.29 cm | 3.21 cm | 7.90° |
| 新机 200 Hz | 8.83° | 11.63 cm | 7.35 cm | 3.47 cm | 3.52° |
| 新机 400 Hz | 9.13° | 13.79 cm | 6.96 cm | 2.72 cm | 3.53° |

![三组起飞与悬停](comparison.png)

新机两档的 1,256 个 PX4 初始参数逐对一致。两档的姿态和角速度均约 500 Hz，位置约 100 Hz。各轮保持直接执行器 Offboard，控制器没有报告电机或舵面饱和。400 Hz 组的悬停误差均值略小，起飞最大水平偏移略大。三组样本不能证明频率本身有稳定优势，旧机与新机之间还同时改变了动力学、碰撞、估计器更新和控制增益。

- 新机 400 Hz 三轮平均外环 100.00 Hz、内环 399.99 Hz。角速度重复采样 0.14%，姿态 0.19%。另测默认 `baseline` 一轮，悬停高度 RMSE 为 10.72 cm。该轮仅验证默认配置和切换，未并入主对照。
- 首次种子 52212 在 26.19 s 出现约 133 ms 的姿态和角速度接收中断。100 ms 状态超时保护停止输出，PX4 随后进入故障保护。未放宽超时。保留[该次日志](baro_02/launch.log)和[原始记录](baro_02/samples.npz)。表中使用同种子的完整重跑 `baro_02_retry`，该轮 DDS 时间同步器发生一次重置，未退出 Offboard。绝对时间戳跨时钟相减无法可靠代表时延。
- 晚期重复试验时记录器以进程内独立设置减少垃圾回收造成的记录间断。控制算法一致。独立记录器接收间隔无法直接代表控制节点收到消息的时间，因此加入了控制节点本地单调时钟计时。

## 持续运行与台架测频

| 新机 100/400 Hz | 悬停高度均值 | 末端相对高度 | 高度 RMSE | 最大高度误差 | 水平 RMS |
|---|---:|---:|---:|---:|---:|
| [90 s，种子 52215](baro_05_long/capture.log) | 0.974 m | 0.994 m | 3.61 cm | 6.52 cm | 4.56 cm |
| [120 s，种子 52216](baro_06_timing/capture.log) | 1.022 m | 1.089 m | 3.72 cm | 11.21 cm | 5.85 cm |

两轮均完成，未触发飞行中故障保护。120 s 记录中外环每 4 个内环周期更新一次，角速度重复比例为 0.24%，最多连续复用两拍。桥接后的电机指令约 399.84 Hz，左右舵指令各约 399.55 Hz。该频率只反映指令到达。

![120 秒时序](timing.png)

| 120 s 控制器单调时钟测量 | 中位数 | 99 分位 | 最大值 |
|---|---:|---:|---:|
| 内环实际周期间隔 | 2.495 ms | 2.843 ms | 4.470 ms |
| 外环实际周期间隔 | 10.000 ms | 10.336 ms | 11.563 ms |
| 角速度消息本机接收至使用 | 0.864 ms | 1.426 ms | 5.082 ms |
| 控制回调开始至指令发布后 | 0.770 ms | 1.188 ms | 3.301 ms |

回调到发布的耗时有 2 拍超过 2.5 ms，不含传感器上行、控制下行或机械响应。没有实机端到端时延数据。姿态和角速度的 2 ms 快速转发只在该 SITL 启动路径开启。当前源码的非 SITL 配置仍为 4 ms，名义上限约 250 Hz，实际固件和链路需要实测。

已加载 ROS 2 环境且有 PX4 反馈时，可运行只读检查。只订阅三个反馈话题，不发送控制或心跳。

```bash
ros2 run phoenix_tailsitter_control adrc_feedback_check --ros-args -p duration_s:=30.0
```

在[新版 SITL](probe_tailsitter.json)和[旧版 SITL](probe_legacy.json)上，用相同的 400/100 Hz 理想定时器回放各 10 s 的消息到达序列。新旧角速度接收率分别为 499.9 和 250.0 Hz，预测重复比例分别为 0.025% 和 37.509%。这项测试不含控制计算负载，旧版实际闭环仍为 200 Hz。

## 独立的源工程硬件约束实验

[复核脚本](hardware_replay.py)在独立进程中把新控制器接入源工程 `benchmark_hardware_limits.py` 的 `multirate` 工况。用新控制器输出驱动数值被控对象，源控制器并行计算相同输入作为校验。源文件和原始结果未写入。该工况从悬停开始，时长 12 s，种子 42，包含复合风、传感器噪声、电压下降、50 Hz PWM 舵机、延迟、舵效降至 65%、质量增加 8% 和惯量缩放至 85%。与上面的 Gazebo 无风起飞分开解读。

| 外环 / 内环 | 三维位置 RMSE | 最大水平偏移 | 峰值倾角 | 舵面饱和占比 |
|---|---:|---:|---:|---:|
| 100 / 200 Hz | 18.00 cm | 43.44 cm | 39.68° | 0.21% |
| 100 / 400 Hz | 18.07 cm | 43.60 cm | 39.28° | 0.17% |

两档均复现[源基准](hardware_replay.json)，位置 RMSE 与源工程已存 CSV 的差小于 1 nm。频率提高后该扰动工况下的位置误差没有明显改善。该模型中的 50 Hz 舵机 PWM 与控制指令频率相互独立。以上均为软件仿真，不能直接据此确认实机可飞性。

## 复现与检查

每轮目录含 `run.json` 配置读回、`launch.log`、`capture.log`、`samples.npz` 和 `flight.ulg`。大文件仅在本机保存。以下脚本只用于本机 Gazebo 软件仿真。它会检查启动进程和工作目录，用私有 PX4 参数、独立 Gazebo 分区、ROS 域 84 及本机 XRCE 端口 19184 启动仿真，随后自动切入 Offboard、解锁该仿真实例和记录。已有同名目录不会覆盖。编号加 52210 为随机种子，重复试验可附加 `_retry`。

```bash
cd /home/zr/PX4-PhoenixDrone-ROS2/ros2_ws/analysis/tailsitter_migration_20261230
bash run.sh baro_07 inner200_07 legacy_07
OPENBLAS_NUM_THREADS=1 python3 -B evaluate.py
```

本轮 [控制器与配置核对](source_check.json)覆盖 1,000 组气动和分配输入及 1,600 个串级 ADRC 周期。另用 [C++ 驱动](check_plugin.cc)加载编译后的 `libTailsitterAlphaAero.so`，按 2 ms 物理步长、40 组双电机和双舵阶跃、2,000 组变化空速调用公开的 Gazebo 更新接口。[插件结果](plugin_check.json)与源工程执行器和气动公式的最大差异为 2.85×10⁻¹⁴ N、1.34×10⁻¹⁵ N·m、1.12×10⁻¹⁶ rad。该核对覆盖力和力矩的计算，整机轨迹仍受接地、噪声、估计与通信影响。

```bash
source /opt/ros/jazzy/setup.bash
source ../../install/setup.bash
source ../../../build/px4_sitl_default/rootfs/gz_env.sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
python3 -B verify_source.py
python3 -B verify_plugin.py
python3 -B hardware_replay.py
python3 -B check_geometry.py
python3 -B check_gui.py tailsitter
python3 -B check_gui.py legacy
python3 -B check_standard.py
sha256sum -c before.sha256
```

[完整单测](colcon_test.log)共 160 项通过。[SDF 校验](sdf_validation.log)、[模型重生成](reproduce_model.log)和[原始文件校验](integrity.log)通过。另对历史 INDI 分析脚本做了[离线运行检查](comparison_smoke.log)。其中带附加限幅与起飞推力保护的刀刃过渡实验整段位置 RMS 达到 21.58 m，仅说明脚本可执行，不能据此认为 INDI 过渡机动已经通过验证。
