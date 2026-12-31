# G1 RGBD MuJoCo 建图与导航仿真

本方案把 G1 的物理仿真、RGBD、里程计和 ROS 时间连接到 RTAB-Map 与 Nav2。
使用 G1 `g1_rgbd.yaml`、v2 DRIVER transport、`control_runtime`、`hmi_runtime`
及 `humanoid/g1_cmd_vel_bridge_node`，不复用 LingLong 的自动 FSM 客户端。

## 编译

在带桌面显示的 x86_64 PC 上，从 `spacemit_robot` 根目录执行：

```bash
source build/envsetup.sh
lunch k3-com260-kit-humanoid-unitree-g1
m -v
source output/staging/setup.bash  # zsh 使用 setup.zsh
```

ROS2 Humble 运行依赖：`ros-humble-rtabmap-ros`、`ros-humble-navigation2`、
`ros-humble-nav2-bringup`，可视化还需 `ros-humble-rtabmap-viz`。
`humanoid_common`、MuJoCo 与 G1 策略模型应已构建／下载，与 `run_g1.sh --sim` 相同。
普通 G1 target 已包含 `humanoid_mujoco`，直接使用上述命令编译 RGBD 仿真。

## 完整启动

```bash
ros2 launch humanoid_mujoco g1_rgbd_bringup.launch.py sdk_root:=$PWD
```

启动内容：G1 RGBD MuJoCo DRIVER、native control/HMI、速度桥、RTAB-Map、
点云／障碍物分割及 Nav2。默认保持 `POWER_OFF`，不会自动进入 RL。
**不要同时运行 `run_g1.sh` 或另一个 G1 DRIVER/control/HMI**；这里已启动这些进程。
任一核心进程退出时，本次仿真 launch 会关闭其余进程。

在另一个终端加载同样环境后：

```bash
./output/staging/bin/run_hmi_tui_g1.sh
```

在 TUI 按 `L` 申请控制权，保留默认的常规运控（LocoMode，策略键 `stand`）。
在状态页用右方向键逐步进入 `DAMP → HOME → ZERO → RL`，每次等过渡完成，
在 `ZERO` 等到 `READY` 后再进入 `RL`。站稳后按 `U` 释放控制权，再发新目标。
也可在[本机控制页](http://127.0.0.1:8766/)依次操作阻尼、复位、准备、策略控制并释放控制权。

用 `ros2 topic echo /g1_cmd_vel_bridge/status --once` 检查速度桥。待命时应看到
`state=RL online=true owner= blocked=false forwarding=false`。收到非零速度并取得控制权后，
`forwarding` 变为 `true`。显式零速度会触发交权。若速度流中断且语音离线，速度桥默认在
0.2 秒后发送零速度，5 秒后释放控制权。停车时短暂出现 `blocked=true` 属正常现象，
HMI 需要收到有效的关节和 IMU 反馈，且速度持续归零至少 0.2 秒，才能完成交接。
若使用了网页的“暂停导航速度并接管”，先取消旧目标并停止发布速度，再释放控制权、
点击“允许导航”并发送新目标。

可以用 ROS `/cmd_vel` 或 TUI 手动走动建图。若改用 TUI，先停止 ROS 速度发布并等待
控制权释放，再按 `L`；不要同时启动之前的 LingLong 自动控制桥。
在 RTAB-Map 可视化中观察地图，或在 RViz 中显示 `/map`、`/camera/cloud`、TF、
Nav2 costmap，并使用 `Nav2 Goal` 发送目标。地图来自 RGBD，`/odom` 为仿真真值，
不是视觉里程计或实机定位算法。

## 使用 G1 全向控制器

默认启动仍使用 RPP。编译本包并加载环境后，在 `spacemit_robot` 根目录用以下命令
启动全向控制器。两套配置每次只启动一套，进入 RL 和释放控制权的步骤相同。

```bash
ros2 launch humanoid_mujoco g1_rgbd_bringup.launch.py sdk_root:=$PWD \
  params:="$PWD/middleware/ros2/simulation/humanoid_mujoco/config/g1_rgbd_nav2_omni.yaml"
```

用 `ros2 param get /controller_server FollowPath.plugin` 确认已加载
`humanoid_mujoco::G1OmniController`。分步启动时把同一个 `params` 参数传给
`g1_rgbd_nav2.launch.py`。修改源码目录的 YAML 后重启导航即可，修改 C++ 则需重新编译安装。

在空旷且已建图的区域，保持目标箭头与当前朝向一致，先试前方 1.6 m，
再试左侧和右侧各 0.7 m。用 `ros2 topic echo /cmd_vel` 观察 `linear.y` 和
`angular.z`。左移时 `linear.y` 为正，右移时为负。最后试原地改变目标朝向。
前向 RGBD 有侧方盲区，局部碰撞检查只能覆盖代价地图中已记录的障碍。

在新 YAML 的 `controller_server.ros__parameters.FollowPath` 下调节以下参数。

- 沿路径前瞻 `lookahead` 米，用横移修正偏差，用路径切线控制朝向。
  步态摆动引起的微小偏差由 `filter_time`、`lateral_deadband` 和 `yaw_deadband`
  抑制，初值分别为 0.16 s、0.035 m 和 0.10 rad。
- 短距离、路径近似直达且目标朝向接近当前朝向时，在 `strafe_distance`
  范围内优先保持目标朝向平移。默认范围为 1.5 m。前进上限 0.45 m/s，横移上限
  0.22 m/s。更改上限时同步检查 `velocity_smoother` 的三轴限速和加减速。
- 如果横移时脚步往前漂，控制器允许在侧移指令里加入最多 0.08 m/s 的负向
  `linear.x` 补偿。设置 `strafe_drift_speed: 0.0` 可关闭补偿。若要限制包括
  恢复行为在内的所有后退指令，同时将 `velocity_smoother.min_velocity` 的第一项改为 0.0。
- 大角度转弯时，航向误差超过 `spin_enter`（0.85 rad）进入原地转向，
  降至 `spin_exit`（0.32 rad）后恢复行走。原地起转下限 `min_spin_rate` 为
  0.30 rad/s，与速度桥的原地补偿一致。终点位置和朝向容差由 `goal_checker`
  设置，分别为 0.15 m 和 0.35 rad。到达后仍可能因收步产生位移。
- 用 `collision_time`（默认 1 s）向前预测当前指令下的矩形足迹，包含横移和旋转。
  若预测到碰撞、未知栅格或越出局部地图，控制器报告失败，由 Nav2 处理停车和恢复。

## 分步启动

```bash
# 终端 1：MuJoCo + RGBD + control/HMI + G1 速度桥
ros2 launch humanoid_mujoco g1_rgbd_sim.launch.py sdk_root:=$PWD

# 终端 2：建图，不启动可视化时传 start_viz:=false
ros2 launch humanoid_mujoco g1_rgbd_slam.launch.py

# 终端 3：导航
ros2 launch humanoid_mujoco g1_rgbd_nav2.launch.py
```

所有建图、导航节点使用 `use_sim_time:=true`。传感器和 TF 使用同一物理快照的
时间戳；`/clock` 与 `/odom` 默认 50 Hz，RGBD 默认 320×240、10 Hz。
射线计算在独立线程中完成，繁忙时丢帧，不阻塞 G1 物理控制循环。

无桌面 CI 可使用 `xvfb-run -a` 包装 launch，在虚拟 X server 下测试。
MuJoCo viewer 的 GLFW 上下文需要 X 显示，不是完全无图形依赖的服务。

## 地图保存与定位

数据库默认保存为 `~/.ros/g1_rgbd_textured_map.db`，正常退出 RTAB-Map 后保留；不会自动删除。
旧的 `g1_rgbd_map.db` 使用重复棋盘格图像，不能直接用于新场景的视觉重定位。
需要新建地图时指定新的绝对路径，例如 `database_path:=/tmp/g1-new-map.db`。
加载已有数据库进行定位：

```bash
ros2 launch humanoid_mujoco g1_rgbd_bringup.launch.py \
  sdk_root:=$PWD localization:=true database_path:=$HOME/.ros/g1_rgbd_textured_map.db
```

也可调用 Nav2 map saver 导出当前 `/map` 为二维占据栅格：

```bash
ros2 run nav2_map_server map_saver_cli -f "$HOME/g1_map" --ros-args -p use_sim_time:=true
```

## 相机外参、场景与接口

相机安装位置来自宇树官方
[g1_29dof_rev_1_0.urdf 的 d435_joint](https://github.com/unitreerobotics/unitree_ros/blob/master/robots/g1_description/g1_29dof_rev_1_0.urdf)
（2026-10-29 查询），与本 SDK 的 `g1_29dof_rev_1_0.xml` 版本对应：

- 父坐标系：`torso_link`。
- 位置：`xyz = [0.0576235, 0.01753, 0.42987] m`。
- 朝向：`rpy = [0, 0.8307767239493009, 0] rad`，约向下俯视 47.6°。

转换为 MuJoCo camera 的 `-Z` 前向、`+Y` 向上坐标约定，再动态发布 ROS optical
TF（`+Z` 前向、`+Y` 向下）。相机固定在 torso，腰部运动时相机外参随之更新，
不是将相机高度直接固定在 pelvis 上。该 URDF 是安装参考，不是单台机器的标定文件。

RGB 与深度采用理想对齐针孔模型；水平 FOV 69°、无畸变为仿真设定，不是实机标定。
沿用 LingLong 的 CPU 射线方法：深度为 optical-Z 方向的米制距离，RGB 来自场景
几何颜色与不重复的地面纹理；没有模拟真实曝光、深度噪声或遮挡伪影。
地面纹理由 `resources/xml/generate_rgbd_floor_texture.py` 生成，MuJoCo 窗口与 RGBD
射线渲染共用 `g1_rgbd_floor_unique.png`。每块 0.5 m 地砖使用固定的颜色编码，
避免规则棋盘格使不同位置的局部画面高度相似。环境包括围墙、箱体和立柱，
留出 G1 出发区域。
`scene_rgbd.xml` 和普通 `scene.xml` 共用带 RGBD 相机的 `g1_29dof_rev_1_0.xml`。
导航障碍物和专用地面纹理仅在 `scene_rgbd.xml` 中配置。
环境几何使用 MuJoCo 默认窗口可见的 group 2，射线只检测此组以去除机器人头部
与四肢的自返回。group 4 默认不可见，因此不用于这套场景。

| 话题 | 类型／说明 |
| --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image`, `rgb8` |
| `/camera/depth/image_raw` | `sensor_msgs/Image`, `32FC1`, 米，未命中为 NaN |
| `/camera/camera_info` | 与 RGB、深度同时间戳的内参 |
| `/camera/cloud`, `/camera/ground`, `/camera/obstacles` | 深度点云、地面和障碍物 |
| `/odom` | `nav_msgs/Odometry`，真值平面位姿，twist 在 child frame 中表达 |
| `/clock` | MuJoCo 仿真时间 |
| `/map` | RTAB-Map 二维栅格 |
| `/cmd_vel` | Nav2 → G1 速度桥 → operator 服务 |

TF 链为 `map → odom → base_footprint → base_link → camera_rgb_optical_frame`。
其中 `map → odom` 由 RTAB-Map 发布，其余由 G1 RGBD DRIVER 发布。

相机参数均在 `launch/g1_rgbd_sim.launch.py` 中声明；例如：

```bash
ros2 launch humanoid_mujoco g1_rgbd_bringup.launch.py \
  sdk_root:=$PWD camera_width:=160 camera_height:=120 camera_rate_hz:=5.0 start_viz:=false
```

默认 RPP 的 Nav2 多节点／costmap 参数集中在 `config/g1_rgbd_nav2.yaml`。
巡航速度为 0.5 m/s，最终接近速度下限为 0.25 m/s。RPP 根据速度在 0.7～1.2 m 之间调整前瞻距离。
速度平滑器的角速度死区为 0.05 rad/s。G1 RGBD 仿真使用 `min_angular_velocity:=0.0`，
速度桥保留行进中的小幅纠偏。原地转向时（`linear.x` 和 `linear.y` 均为零），
速度桥将非零角速度指令的幅值提高到至少 0.3 rad/s，方向不变，零指令仍停车。
启动时可传入 `min_in_place_angular_velocity:=0.0` 关闭原地转向补偿做对照。
Nav2 报告到达后，机器人仍可能收步前移。
更换策略或场景后，应重新验证速度和目标容差；速度低于策略可行走范围时可能停滞。
传感器、SLAM 和速度桥的参数在对应 launch 中，不需要单独的 driver YAML。

## 验证

- 模型测试覆盖官方相机外参、optical 方向、中心深度射线、默认窗口的场景可见性、
  场景隔离、29 维执行器布局和导航交接所需的关节及 IMU 反馈标记。
- 使用虚拟 X server 启动完整 bringup，验证 RGB/深度、内参、TF、点云、地图和
  Nav2 lifecycle；320×240 深度图在测试姿态下全部像素有效。
- 在默认 `stand` 策略下进入 `RL` 并释放控制权，连续发送两个前方 0.5 米的
  `NavigateToPose` 目标。两次均返回成功，停车后速度桥均恢复到 `blocked=false`。
- `g1_omni_controller` 单元测试覆盖路径投影、步态摆动、横移补偿、转向切换、
  平面限速和足迹碰撞检查。
- 在 `scene_rgbd.xml`、`stand` 策略和全向配置下，从初始位置依次发送相对目标，
  前进 1.6 m、左移和右移各 0.7 m、原地左转 90°、前进 2.5 m、左移和右移各
  1.1 m，最后发往地图坐标 `(4.35 m, -0.25 m, -1.1 rad)` 绕过箱体。
  本次仿真 8 个目标均在 Nav2 容差内返回成功。两段直行和四段横移期间，
  `/cmd_vel` 的角速度采样均为零。实际机身仍有小幅偏航，结果仅供仿真对照。
