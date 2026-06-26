# 科目一：事故勘探与处理 - 仿真自动驾驶项目

## 比赛环境
- **操作系统**: Ubuntu 22.04
- **ROS2 发行版**: Humble Hawksbill
- **仿真平台**: Gazebo Classic
- **编程语言**: Python 3 / C++

## 项目概述

本项目为"智能制造赛道-无人车组"比赛**科目一**的完整仿真实现。

### 比赛场景
某工厂发生事故，人员无法进入。无人车需自主进入厂区进行勘探：
1. 前往指定区域，寻找并识别建筑号码
2. 在救援室门口推开障碍物，进入救援室
3. 识别场景中的 AprilTag 标记并在 RViz 中标定

### 评分标准 (满分100分)
| 序号 | 评分项 | 分值 | 说明 |
|------|--------|------|------|
| 1 | Gazebo建图与导航 | 15分 | 搭建地图，生成2D占用栅格地图 |
| 2 | 建筑号码视觉识别 | 15分 | 识别5个号码，终端打印类别 |
| 3 | 障碍物交互 | 20分 | 推离救援室门口障碍物并驶入 |
| 4 | AprilTag标定与识别 | 20分 | 实时在RViz中标记Tag位姿 |
| 5 | 算法创新性 | 15分 | 算法原创性、鲁棒性 |
| 6 | 技术文档 | 15分 | 文档规范、节点图、原理解释 |

## 目录结构

```
ros2_ws/
├── README.md                           # 本文件
├── src/
│   ├── competition_world/              # Gazebo 工厂世界包
│   │   ├── worlds/factory.world        # 核心：工厂仿真地图
│   │   ├── launch/spawn_world.launch.py
│   │   ├── models/                     # 自定义模型
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   ├── competition_vehicle/            # 救援无人车模型包
│   │   ├── urdf/rescue_vehicle.urdf.xacro  # 车辆URDF
│   │   ├── launch/spawn_vehicle.launch.py
│   │   ├── config/vehicle_display.rviz
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   └── competition_tasks/              # 任务节点包
│       ├── competition_tasks/
│       │   ├── number_recognizer.py    # 号码识别节点
│       │   ├── april_tag_detector.py   # AprilTag检测节点
│       │   └── obstacle_pusher.py      # 障碍物推离节点
│       ├── launch/
│       │   ├── competition_bringup.launch.py  # 一键启动
│       │   └── slam_navigation.launch.py      # SLAM建图
│       ├── config/
│       │   ├── slam_params.yaml
│       │   └── competition_params.yaml
│       ├── scripts/start.sh            # 启动脚本
│       ├── setup.py
│       └── package.xml
```

## 环境依赖

### 系统要求
```bash
# Ubuntu 22.04 + ROS2 Humble 基础安装
# 参考: https://docs.ros.org/en/humble/Installation.html
```

### 必需软件包
```bash
# Gazebo 相关
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control

# SLAM
sudo apt install ros-humble-slam-toolbox

# 导航 (可选)
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup

# TF 相关
sudo apt install ros-humble-robot-state-publisher ros-humble-joint-state-publisher

# Xacro
sudo apt install ros-humble-xacro

# RViz2
sudo apt install ros-humble-rviz2

# 键盘控制 (调试用)
sudo apt install ros-humble-teleop-twist-keyboard
```

### Python 依赖
```bash
pip3 install opencv-python numpy
pip3 install apriltag  # AprilTag 检测库 (推荐)
# 如果没有 apriltag，代码会自动回退到 OpenCV Aruco
```

## 安装与构建

```bash
# 1. 将 ros2_ws 目录复制到 Ubuntu 系统中
# 2. 进入工作空间
cd ros2_ws

# 3. 安装依赖
rosdep install --from-paths src --ignore-src -r -y

# 4. 构建
colcon build --symlink-install

# 5. 加载环境
source install/setup.bash
```

## 使用方法

### 方式一：一键启动（推荐）

```bash
source install/setup.bash
ros2 launch competition_tasks competition_bringup.launch.py
```

### 方式二：使用启动脚本

```bash
chmod +x src/competition_tasks/scripts/start.sh
./src/competition_tasks/scripts/start.sh
```

### 方式三：分步启动

```bash
# 终端1: 启动 Gazebo 世界
ros2 launch competition_world spawn_world.launch.py

# 终端2: 生成车辆
ros2 launch competition_vehicle spawn_vehicle.launch.py

# 终端3: 启动 SLAM 建图
ros2 launch competition_tasks slam_navigation.launch.py

# 终端4: 启动任务节点
ros2 run competition_tasks number_recognizer &
ros2 run competition_tasks april_tag_detector &
ros2 run competition_tasks obstacle_pusher &
```

### 手动控制车辆（调试）

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/rescue_vehicle/cmd_vel
```

### 保存地图

```bash
# 完成建图后保存2D占用栅格地图
ros2 run nav2_map_server map_saver_cli -f ~/competition_map
```

## 工厂地图说明

```
┌──────────────────────────────────────┐  y=10
│  ┌──────┐  ┌──────┐  ┌────────────┐ │
│  │  01  │  │  02  │  │  救援室    │ │
│  │主厂房│  │ 仓库 │  │ [障碍物]   │ │  y=8.5
│  │[Tag0]│  │[Tag1]│  │  [Tag4]    │ │
│  └──┬───┘  └──┬───┘  └────┬───────┘ │
│     │         │           │         │
│═════╪═════════╪═══════════╪═════    │  ← 道路
│     │         │           │         │
│  ┌──┴───┐  ┌──┴───┐  ┌───┴────┐   │
│  │  03  │  │  04  │  │   05   │   │
│  │加工  │  │原料  │  │ 办公楼 │   │
│  │[Tag2]│  │[Tag3]│  │        │   │
│  └──────┘  └──────┘  └────────┘   │  y=-5
│         ▲ 入口 ▲                   │
└──────────────────────────────────────┘  y=-10
x=-12                              x=12
```

- **建筑 01-05**: 各有一块号码牌（蓝色标识）
- **AprilTag 0-4**: tag36h11 族，尺寸 0.3m，分布在建筑外墙
- **救援室**: 门口有3个橙色桶状障碍物(5kg, 可推动)
- **车辆起点**: 南侧入口处 (0, -7.5)

## 车辆模型参数

| 参数 | 值 |
|------|-----|
| 底盘尺寸 | 0.8m × 0.5m × 0.2m |
| 车轮直径 | 0.2m |
| 轮距 | 0.56m |
| 驱动方式 | 4轮差速 |
| RGB相机 | 640×480, 30fps, 60° HFOV |
| 2D LiDAR | 360°, 12m量程, 10Hz |
| IMU | 100Hz更新率 |
| 最大扭矩 | 15 Nm |

## 话题列表

| 话题 | 类型 | 说明 |
|------|------|------|
| `/rescue_vehicle/cmd_vel` | Twist | 车辆速度控制 |
| `/rescue_vehicle/odom` | Odometry | 里程计 |
| `/rescue_vehicle/scan` | LaserScan | 2D LiDAR |
| `/rescue_vehicle/rgb_camera/image_raw` | Image | RGB相机 |
| `/rescue_vehicle/rgb_camera/camera_info` | CameraInfo | 相机内参 |
| `/apriltag/markers` | MarkerArray | AprilTag RViz标记 |
| `/competition/recognized_numbers` | String | 识别到的号码 |
| `/competition/obstacle_status` | String | 障碍物状态 |
| `/competition/command` | String | 指令话题 |

## 提交要求

按照比赛规则，需提交：
1. **一键启动脚本** (`start.sh`) - 已提供
2. **演示视频** (MP4, ≤5分钟, ≤100MB) - Gazebo + RViz 同屏录制
3. **技术文档** (PDF) - 包含算法原理、节点图、TF树等

## 故障排除

| 问题 | 解决方案 |
|------|----------|
| Gazebo 启动后无画面 | 检查显卡驱动: `glxinfo | grep "OpenGL"` |
| 车辆不移动 | 检查 cmd_vel 话题映射: `ros2 topic echo /rescue_vehicle/cmd_vel` |
| AprilTag 检测不到 | 确保 tag 在相机视野内，检查光照 |
| SLAM 地图漂移 | 降低车速，确保回环检测正常工作 |
| 构建失败 | 检查依赖: `rosdep check --from-paths src --ignore-src` |
