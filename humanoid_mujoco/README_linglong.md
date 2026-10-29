# 人形机器人 RL MuJoCo ROS2 仿真

`humanoid_mujoco` 提供可复用于不同人形机器人的 RL MuJoCo ROS2
仿真集成框架，当前包含同实例 3D LiDAR 驱动。包内的 launch、参数和模型配置以
`linglong_` 为前缀，表示它们是
LingLong 专用方案。3D LiDAR 仿真与 RL 控制环运行在同一个 MuJoCo 实例上，并发布
以下 ROS2 话题：

- `/points`：由 `lidar3d_site` 模拟生成的 3D LiDAR 点云
- `/points/ground`：由 `rtabmap_util/obstacles_detection` 分割出的地面点云
- `/points/obstacles`：由 `rtabmap_util/obstacles_detection` 分割出的障碍物点云
- `/odom`：投影到 `base_footprint` 的浮动基座里程计
- `/tf`：坐标变换链 `odom -> base_footprint -> base_link -> lidar3d_link`
- `/clock`：仿真时间

RGBD 方案使用头部前方的 `rgbd_camera`，并发布：

- `/camera/image_raw`：`rgb8` 彩色图像
- `/camera/depth/image_raw`：`32FC1` 米制深度图
- `/camera/camera_info`：针孔相机内参
- `/camera/cloud`：由 `rtabmap_util/point_cloud_xyz` 生成的点云
- `/camera/ground`、`/camera/obstacles`：供 Nav2 使用的分割点云
- `/tf`：动态坐标变换 `base_link -> camera_rgb_optical_frame`

默认分辨率为 `640x480`、频率为 `10 Hz`。RGBD 图像由 CPU 射线生成，较高分辨率
会显著降低仿真实时率，可通过驱动参数按需调低。深度和几何体颜色来自 MuJoCo
场景，不依赖额外 OpenGL/EGL 离屏上下文。

该方案不会启动原生 `driver_runtime`。本节点使用相同的 transport `DRIVER`
角色，`control_runtime` 则继续运行现有的 LingLong FSM 和 RL 推理。使用本方案时，
不要同时启动原生 `driver_runtime`，否则两个 DRIVER 端点会发生冲突。

3D LiDAR 安装在 `head_pitch_link` 顶部，其 TF 根据 MuJoCo site 的实时位姿发布。
Nav2 的速度平滑器最终输出到 `/cmd_vel`，并由 `humanoid_nav_rl_bridge` 转发给 RL 运控。

## 文件命名

LingLong 文件统一采用 `linglong_<sensor>_<role>`：

| role | launch 职责 | config 职责 |
|---|---|---|
| `sim` | MuJoCo、传感器与可选 RL 控制 | - |
| `slam` | RTAB-Map 建图或定位 | - |
| `nav2` | Nav2 导航 | Nav2 参数 |
| `bringup` | 完整仿真、SLAM、导航和运控 | - |
| `driver` | - | MuJoCo ROS2 传感器参数 |

## 安装依赖

```bash
sudo apt install ros-dev-tools ros-humble-ros-base \
python3-numpy 'ros-humble-cartographer*' 'ros-humble-nav*' libpcap-dev libuvc-dev \
ros-humble-filters ros-humble-turtlesim ros-humble-camera-info-manager  ros-humble-pcl-ros \
ros-humble-image-common ros-humble-image-geometry ros-humble-robot-localization \
ros-humble-joint-state-publisher liblgpio-dev libgpiod-dev 'ros-humble-rtabmap*' \
ros-humble-tf-transformations ros-humble-aruco-markers-msgs
```

## 编译

```bash
cd spacemit_robot
source build/envsetup.sh
lunch k3-com260-kit-humanoid-linglong
m -v
```

## 启动同实例 MuJoCo、RL、3D LiDAR、SLAM 与 Nav2

```bash
source /opt/ros/humble/setup.bash
source output/staging/setup.bash

ros2 launch humanoid_mujoco linglong_lidar_bringup.launch.py \
  sdk_root:=/path/to/spacemit_robot \
  auto_fsm:=true \
  auto_policy:=walk_mjlab
```

当前 `mujoco_sim` 后端会打开 GLFW 仿真窗口，因此需要在带桌面显示的会话中运行。

## 启动同实例 MuJoCo、RL、RGBD、SLAM 与 Nav2

```bash
hmi_runtime /path/to/spacemit_robot/application/native/humanoid_linglong/config/linglong_mujoco_rgbd.yaml --sim
```

```bash
source /opt/ros/humble/setup.bash
source output/staging/setup.bash

ros2 launch humanoid_mujoco linglong_rgbd_bringup.launch.py \
  sdk_root:=/path/to/spacemit_robot \
  auto_fsm:=true \
  auto_policy:=walk_mjlab
```

单独验证 RGBD 驱动时可运行：

```bash
ros2 launch humanoid_mujoco linglong_rgbd_sim.launch.py \
  sdk_root:=/path/to/spacemit_robot
```

## 分步启动 RGBD 仿真、RL、SLAM 与 Nav2

需要独立观察或调试各模块时，可将完整 RGBD bringup 拆分到四个终端中启动。
每个终端先加载相同的 ROS2 和 SDK 环境：

```bash
source /opt/ros/humble/setup.bash
source /path/to/spacemit_robot/output/staging/setup.bash
export SDK_ROOT=/path/to/spacemit_robot
```

### 1. 启动 MuJoCo、control_runtime 和 RGBD

```bash
ros2 launch humanoid_mujoco linglong_rgbd_sim.launch.py \
  sdk_root:=$SDK_ROOT \
  robot_config_path:=$SDK_ROOT/application/native/humanoid_linglong/config/linglong_mujoco_rgbd.yaml \
  start_control:=true
```

等待 MuJoCo 窗口和 `control_runtime` 正常启动后，再启动 RL 控制桥。

### 2. 自动进入 RL 模式

```bash
ros2 launch humanoid linglong_nav_rl_bridge.launch.py \
  robot_config_path:=$SDK_ROOT/application/native/humanoid_linglong/config/linglong_mujoco_rgbd.yaml \
  auto_fsm:=true \
  auto_policy:=walk_mjlab
```

该节点会自动请求执行
`POWER_OFF -> DAMP -> HOME -> ZERO -> RL`。可在另一个终端检查控制状态：

```bash
ros2 topic echo /humanoid_nav_rl_bridge/status
```

正常进入 RL 后，状态中应显示 `control=online`、`mode=RL` 和
`policy=walk_mjlab`。

### 3. 启动 RTAB-Map RGBD SLAM

```bash
ros2 launch humanoid_mujoco linglong_rgbd_slam.launch.py \
  use_sim_time:=true \
  localization:=false \
  start_viz:=true
```

`start_viz:=true` 会同时启动 `rtabmap_viz`。等待 RTAB-Map 正常接收 RGBD、
里程计和 TF，并生成地图后，再启动 Nav2。

### 4. 启动 Nav2

```bash
ros2 launch humanoid_mujoco linglong_rgbd_nav2.launch.py \
  use_sim_time:=true \
  params:=$SDK_ROOT/output/staging/share/humanoid_mujoco/config/linglong_rgbd_nav2.yaml
```

MuJoCo driver 发布的 RGBD、里程计和 TF 使用仿真时间，因此 RTAB-Map 和 Nav2
必须统一设置 `use_sim_time:=true`。使用 `false` 会造成消息时间戳与 TF 时间基准
不一致，可能出现 TF extrapolation、消息丢弃或地图不更新。

如果只需要拆成三步，也可以先使用完整 bringup 启动仿真和 RL，但关闭 SLAM、
Nav2 与可视化：

```bash
ros2 launch humanoid_mujoco linglong_rgbd_bringup.launch.py \
  sdk_root:=$SDK_ROOT \
  auto_fsm:=true \
  auto_policy:=walk_mjlab \
  start_slam:=false \
  start_nav2:=false \
  start_viz:=false
```

随后分别执行步骤 3 和步骤 4。
