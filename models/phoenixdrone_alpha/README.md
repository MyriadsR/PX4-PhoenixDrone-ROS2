# PhoenixDrone Alpha 仿真机体

4023 的默认 `model.sdf` 是指向 `model.tailsitter.sdf` 的相对符号链接，
配套 `Tailsitter-control` 的 `ADRC` 分支（`b8958b9`）机体参数。ADRC 与 Alpha INDI
共用此模型。普通版 `phoenixdrone`（4022）保持原配置。

## 切换机体

构建 PX4、Gazebo 插件和 ROS 2 包后，在已加载 ROS 2 工作区的终端运行以下命令。
默认仅显示，不解锁或输出控制。

```bash
ros2 launch phoenix_tailsitter_control tailsitter_adrc_takeoff.launch.py \
  airframe:=tailsitter profile:=baro headless:=false
```

停掉当前实例后，将 `airframe:=tailsitter` 改为 `airframe:=legacy` 即可回到旧的
CATIA 外形、盒式碰撞体、原动力学、200/100 Hz ADRC 和原通道映射。
通过 `profile:=baseline` 可独立切换到五次参考与 GPS 定高。
两种入口均为每轮运行创建独立的模型路径和 PX4 参数副本，切换时无需手改链接。
手动只换 SDF 会导致质量、控制分配和执行器量程不匹配。

- `model.tailsitter.sdf` 为新机体，默认外环 100 Hz、内环 400 Hz。
- `model.catia.sdf` 保留上一次只更新 CATIA 外观的机体及 PhoenixVisuals 显示插件。
- `model.original.sdf` 保留最早的 Alpha 外形和物理设置，所用网格在相邻的
  `phoenixdrone/meshes` 中。

## 坐标、接触和惯量

- 机身、机翼、电机和短尾撑沿用 `meshes/airframe.dae`，两片桨和两片升降副翼
  使用独立网格。CAD 的右、背、尾分别映射到 Gazebo 机体系的 −Y、−X、−Z。
  新模型的原点在接地平面，和旧模型相比全部外观沿 Z 一起平移了 −0.170 m。
- 新机的实际旋翼关节、可视桨轴和驱动力臂均以 346 mm 桨轴间距为准。
  沿用项目关节名，Gazebo 的 `rotor_right` 位于 +Y，对应 TS 左桨和电机通道 0。
  TS 右桨对应通道 1。舵面绕 CAD 铰链孔中心线旋转，右、左舵对应通道 0、1，
  PX4 归一化命令与物理舵角符号相反。显示与碰撞直接跟随四个活动 link。
- 分件凸包共 17 个，另有两只电机圆柱、两只半径 88.9 mm 的桨盘和两块尾撑接地面。
  凸包保留极值顶点，简化时检查顶点到凸包外侧面的距离，阈值 1.25 mm。
  两个接地面各约 17 × 10 mm。桨盘是旋转包络近似，未建模单片桨叶撞击或材料变形。
- 采用源配置中舵臂 `l_dx` 使用的距机鼻 198 mm 站位作为整机重心，横向居中，
  位于推力轴所在平面，距地面 243.9581 mm。这是装配假设，未经实机称重复核。
  IMU 与气动力参考点位于该重心。保留虚拟传感器和 15 g 空速计。
- 整机质量 1.257 kg。为多刚体建模，两只旋翼各取 5 g、两个舵面关节各取 1 g。
  用平行轴定理扣除活动部件及空速计后，剩余机身为 1.230 kg。中立位合成的整机
  质量、重心和惯量张量由 `test_tailsitter_model.py` 独立复算。气动插件独自施力，
  电机插件的推力和反扭矩系数为零。机型专用 `worlds/stars_ts.sdf` 重力为 9.81 m/s²。

## 重建碰撞体和物理配置

在 PX4 工程根目录执行以下命令。脚本依赖 NumPy 和 SciPy，读取现有的五个 DAE、
`model.catia.sdf`、空速计模型、共享世界和本地 `TailsitterConfig`，只生成新模型、
碰撞网格和私有世界。可加 `--out` 将结果写入临时目录进行比对。

```bash
python3 ros2_ws/src/phoenix_tailsitter_control/scripts/generate_tailsitter_model.py
```

如修改电机或舵面量程，需同时更新 PX4 的
`ROMFS/px4fmu_common/init.d-posix/airframes/4023_gz_phoenixdrone_alpha` 并重新构建。
启动方法和只读测频方法见 [ROS 2 控制说明](../../../../../ros2_ws/src/phoenix_tailsitter_control/README.md)。

## 重新导出网格

正常运行使用已导出的 DAE，不依赖 CATIA 或 Python 制模工具。
如需重新导出，准备含 NumPy、SciPy、VTK、Gmsh、fast-simplification 和
pycollada 的 Python 环境，在本目录运行以下命令。

```bash
python3 export_catia.py "/home/zr/Master's thesis/modify/FIN_SUPPORT_SHORT"
```

脚本读取 `stability_check` 中已应用装配变换的 15 份网格和
`CATIA_7x5_VIEWS` 中的 4 份 STEP，按当前型号的定位基准生成五个 DAE。
若更换了 CAD 尺寸或部件编号，需要复核轴线和脚本打印的四组 visual 位姿。
