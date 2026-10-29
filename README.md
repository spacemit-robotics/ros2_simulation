# ROS2 仿真

## 项目简介

本仓库提供机器人仿真与 ROS2 的集成能力，连接仿真传感器、运动控制、SLAM
和导航模块。当前 `humanoid_mujoco` 包面向人形机器人 RL MuJoCo 仿真，提供
Unitree G1 RGBD 和 LingLong 3D LiDAR／RGBD 建图与导航方案。

## 功能特性

- 支持 MuJoCo 与 RL 运控运行在同一机器人实例。
- 支持 3D LiDAR 和 RGBD 相机仿真。
- 支持发布点云、图像、里程计、TF 和仿真时钟。
- 支持接入 RTAB-Map、Nav2 和人形机器人速度控制桥。
- 提供 G1 RGBD 仿真驱动、原生 control/HMI 和速度桥的集成启动。
- 提供按机器人划分的启动文件、Nav2 参数与使用文档。
- 仿真 driver 与原生 `driver_runtime` 不能同时启动。

## 支持方案

| 机器人 | 传感器 | 完整启动入口 | 使用文档 |
| --- | --- | --- | --- |
| Unitree G1 | RGBD | `g1_rgbd_bringup.launch.py` | [G1 指南](humanoid_mujoco/README_g1.md) |
| LingLong | RGBD | `linglong_rgbd_bringup.launch.py` | [LingLong 指南](humanoid_mujoco/README_linglong.md) |
| LingLong | 3D LiDAR | `linglong_lidar_bringup.launch.py` | [LingLong 指南](humanoid_mujoco/README_linglong.md) |

G1 通过 TUI 手动选择策略并进入 RL，速度桥仅在健康 RL 状态下转发速度命令。
LingLong 可通过 `auto_fsm` 和 `auto_policy` 自动切换状态与策略。

## 快速开始

以下流程在 `spacemit_robot` 根目录执行。

### 环境准备

准备带桌面显示的 x86_64 PC、Ubuntu 22.04、ROS2 Humble、MuJoCo 及
RTAB-Map/Nav2 运行环境。加载构建环境后，按机器人下载 RL 策略模型：

```bash
source build/envsetup.sh

# Unitree G1
download_models_g1.sh

# LingLong（选择此机器人时执行）
# download_models_linglong.sh
```

具体依赖安装方式参阅
[G1 指南](humanoid_mujoco/README_g1.md)和
[LingLong 指南](humanoid_mujoco/README_linglong.md)。

### 构建编译

```bash
source build/envsetup.sh
lunch k3-com260-kit-humanoid-unitree-g1
# LingLong 改用：lunch k3-com260-kit-humanoid-linglong
m -C
m -R
```

`m -C` 构建 MuJoCo、RL 和人形机器人 native underlay，`m -R` 构建 ROS2 包。
也可在选择 target 后执行 `m -v` 完整构建。

### G1 RGBD 建图与导航

```bash
source /opt/ros/humble/setup.bash
source output/staging/setup.bash

ros2 launch humanoid_mujoco g1_rgbd_bringup.launch.py sdk_root:=$PWD
```

该入口默认启动 MuJoCo RGBD driver、`control_runtime`、`hmi_runtime`、
G1 速度桥、RTAB-Map 和 Nav2。初始状态为 `POWER_OFF`。

在另一个终端加载相同环境，运行 `run_hmi_tui_g1.sh`，按 `L` 申请控制权，选择
`walk_mnn`，按现有流程进入 `DAMP → HOME → ZERO → RL`，再按 `U` 释放控制权给
ROS。之后可通过 `/cmd_vel` 走动建图，或在 RViz 中使用 `Nav2 Goal` 发送目标。
不要同时启动 `run_g1.sh` 或另一组 G1 driver/control/HMI 进程。

RGBD 默认分辨率为 320×240、频率为 10 Hz，`/odom` 与 `/clock` 默认 50 Hz。
RGBD、TF 和里程计来自同一物理快照，图像射线计算在独立线程执行。
`/odom` 为仿真真值，地图由 RTAB-Map 根据 RGBD 生成。

### LingLong RGBD 建图与导航

使用 LingLong target 构建后，加载 ROS2 和 staging 环境并运行：

```bash
ros2 launch humanoid_mujoco linglong_rgbd_bringup.launch.py \
  sdk_root:=$PWD \
  auto_fsm:=true \
  auto_policy:=walk_mjlab
```

## 详细使用

- [G1 指南](humanoid_mujoco/README_g1.md)：RGBD 仿真、TUI 控制权交接、分步启动、
  地图保存与定位、相机参数、话题和模型测试。
- [LingLong 指南](humanoid_mujoco/README_linglong.md)：3D LiDAR／RGBD 仿真、
  自动进入 RL、分步启动、参数配置和话题说明。

启动文件按 `<robot>_<sensor>_<role>.launch.py` 命名，`sim`、`slam`、`nav2`
分别启动仿真、建图／定位和导航，`bringup` 集成完整流程。

## 常见问题

- 找不到 ROS2 环境：确认 `/opt/ros/humble/setup.bash` 存在，并在启动前加载。
- 找不到策略模型：按机器人执行 `download_models_g1.sh` 或
  `download_models_linglong.sh`。
- 地图不更新或 TF 报错：仿真中的 RTAB-Map 和 Nav2 应统一使用
  `use_sim_time:=true`。
- control 离线：确认 `control_runtime` 已启动，且没有同时运行原生
  `driver_runtime`。
- G1 不响应 `/cmd_vel`：确认已选择 `walk_mnn` 并进入健康 RL 状态，且已在
  TUI 按 `U` 释放控制权；G1 速度桥不会自动切换状态或策略。
- MuJoCo 窗口无法打开：确认当前会话有 X 显示；无桌面 CI 可使用
  `xvfb-run -a` 包装 launch。
- 首次执行 `m -R` 链接失败：先执行 `m -C` 构建并安装 native underlay。

## 版本与发布

当前软件包版本和依赖信息以各包的 `package.xml` 为准。当前方案基于 ROS2 Humble，
配置文件与启动接口在正式发布前可能调整。

## 贡献方式

请从最新主分支创建功能或修复分支，确保构建和 lint 检查通过后提交 Pull Request。
贡献者与维护者名单见：`CONTRIBUTORS.md`。

## License

本组件源码文件头声明为 Apache-2.0，最终以本目录 `LICENSE` 文件为准。
