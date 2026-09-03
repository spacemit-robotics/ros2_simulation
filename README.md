# ROS2 仿真

## 项目简介

本仓库提供机器人仿真与 ROS2 的集成能力，连接仿真传感器、运动控制、SLAM
和导航模块。当前 `humanoid_mujoco` 包面向人形机器人 RL MuJoCo 仿真，并提供
LingLong 专用配置。

## 功能特性

- 支持 MuJoCo 与 RL 运控运行在同一机器人实例。
- 支持 3D LiDAR 和 RGBD 相机仿真。
- 支持发布点云、图像、里程计、TF 和仿真时钟。
- 支持接入 RTAB-Map、Nav2 和人形机器人速度控制桥。
- 当前提供 LingLong 启动与参数配置，其他人形机器人需要补充对应配置。
- 仿真 driver 与原生 `driver_runtime` 不能同时启动。

## 快速开始

以下流程在 `spacemit_robot` 根目录执行。

### 环境准备

准备 Ubuntu 22.04、ROS2 Humble、MuJoCo 及 RTAB-Map/Nav2 运行环境，并下载
LingLong RL 策略模型：

```bash
source build/envsetup.sh
download_models_linglong.sh
```

具体依赖安装方式参阅
[`humanoid_mujoco/README.md`](humanoid_mujoco/README.md)。

### 构建编译

```bash
source build/envsetup.sh
lunch k3-com260-kit-humanoid-linglong
m -C
m -R
```

`m -C` 构建 MuJoCo、RL 和人形机器人 native underlay，`m -R` 构建 ROS2 包。

### 运行示例

```bash
source /opt/ros/humble/setup.bash
source output/staging/setup.bash

ros2 launch humanoid_mujoco linglong_rgbd_bringup.launch.py \
  sdk_root:=$PWD \
  auto_fsm:=true \
  auto_policy:=walk_mjlab
```

## 详细使用

3D LiDAR、RGBD、分步启动、参数配置和话题说明参阅
[`humanoid_mujoco/README.md`](humanoid_mujoco/README.md)。后续完整使用方法以
SpacemiT Robot 官方文档为准。

## 常见问题

- 找不到 ROS2 环境：确认 `/opt/ros/humble/setup.bash` 存在，并在启动前加载。
- 找不到 `policy.onnx`：执行 `download_models_linglong.sh` 下载策略模型。
- 地图不更新或 TF 报错：仿真中的 RTAB-Map 和 Nav2 应统一使用
  `use_sim_time:=true`。
- control 离线：确认 `control_runtime` 已启动，且没有同时运行原生
  `driver_runtime`。
- 首次执行 `m -R` 链接失败：先执行 `m -C` 构建并安装 native underlay。

## 版本与发布

当前软件包版本和依赖信息以各包的 `package.xml` 为准。当前方案基于 ROS2 Humble，
配置文件与启动接口在正式发布前可能调整。

## 贡献方式

请从最新主分支创建功能或修复分支，确保构建和 lint 检查通过后提交 Pull Request。
贡献者与维护者名单见：`CONTRIBUTORS.md`。

## License

本组件源码文件头声明为 Apache-2.0，最终以本目录 `LICENSE` 文件为准。
