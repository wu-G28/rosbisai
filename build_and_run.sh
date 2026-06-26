#!/bin/bash
# ================================================================
# 科目一：一键构建 + 运行脚本
# 使用方法: chmod +x build_and_run.sh && ./build_and_run.sh
# ================================================================
set -e

echo "============================================"
echo "  科目一：事故勘探与处理"
echo "  Ubuntu 22.04 + ROS2 Humble + Gazebo"
echo "============================================"

# Source ROS2
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
    echo "✅ ROS2 Humble 已加载"
else
    echo "❌ 未找到 ROS2 Humble"
    exit 1
fi

# Build
echo ""
echo "🔨 构建工作空间..."
colcon build --symlink-install
echo "✅ 构建完成"

# Source workspace
source install/setup.bash

# Launch
echo ""
echo "🚀 启动仿真环境..."
ros2 launch competition_tasks competition_bringup.launch.py
