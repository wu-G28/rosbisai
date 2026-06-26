#!/bin/bash
# ================================================================
# 科目一：事故勘探与处理 - 一键启动脚本
# 使用方法:
#   chmod +x start.sh
#   ./start.sh [选项]
#
# 选项:
#   --no-rviz       不启动 RViz
#   --no-slam       不启动 SLAM
#   --no-tasks      不启动任务节点
#   --manual        手动模式（仅启动Gazebo+车辆，不自动运行任务）
# ================================================================

set -e

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

echo -e "${BLUE}============================================================${NC}"
echo -e "${BLUE}   科目一：事故勘探与处理 - 仿真启动脚本${NC}"
echo -e "${BLUE}   Ubuntu 22.04 + ROS2 Humble + Gazebo${NC}"
echo -e "${BLUE}============================================================${NC}"

# 检查 ROS2 环境
if [ -z "$ROS_DISTRO" ]; then
    echo -e "${YELLOW}ROS2 环境未加载，尝试 source...${NC}"
    if [ -f /opt/ros/humble/setup.bash ]; then
        source /opt/ros/humble/setup.bash
        echo -e "${GREEN}✅ ROS2 Humble 环境已加载${NC}"
    else
        echo -e "${RED}❌ 未找到 ROS2 Humble，请先安装 ROS2${NC}"
        exit 1
    fi
fi

# 解析参数
USE_RVIZ=true
USE_SLAM=true
USE_TASKS=true
MANUAL_MODE=false

for arg in "$@"; do
    case $arg in
        --no-rviz)
            USE_RVIZ=false
            ;;
        --no-slam)
            USE_SLAM=false
            ;;
        --no-tasks)
            USE_TASKS=false
            ;;
        --manual)
            MANUAL_MODE=true
            ;;
        --help|-h)
            echo "用法: $0 [选项]"
            echo "  --no-rviz    不启动 RViz"
            echo "  --no-slam    不启动 SLAM"
            echo "  --no-tasks   不启动任务节点"
            echo "  --manual     手动模式"
            exit 0
            ;;
    esac
done

# 工作空间路径
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/../../.." && pwd)"

echo -e "${GREEN}工作空间: ${WS_DIR}${NC}"

# 构建工作空间（如果需要）
if [ ! -d "$WS_DIR/build" ]; then
    echo -e "${YELLOW}首次运行，正在构建工作空间...${NC}"
    cd "$WS_DIR"
    colcon build --symlink-install
    echo -e "${GREEN}✅ 构建完成${NC}"
fi

# Source 工作空间
if [ -f "$WS_DIR/install/setup.bash" ]; then
    source "$WS_DIR/install/setup.bash"
    echo -e "${GREEN}✅ 工作空间已加载${NC}"
fi

# 检查 Gazebo
if ! command -v gazebo &> /dev/null; then
    echo -e "${RED}❌ 未找到 Gazebo，请先安装: sudo apt install ros-humble-gazebo-ros-pkgs${NC}"
    exit 1
fi

# 检查必要的 Python 依赖
echo -e "${YELLOW}检查 Python 依赖...${NC}"
python3 -c "import cv2" 2>/dev/null || echo -e "${YELLOW}⚠️  OpenCV 未安装，请运行: pip3 install opencv-python${NC}"
python3 -c "import numpy" 2>/dev/null || echo -e "${YELLOW}⚠️  NumPy 未安装，请运行: pip3 install numpy${NC}"

# AprilTag 库检查
python3 -c "import apriltag" 2>/dev/null && echo -e "${GREEN}✅ apriltag 库可用${NC}" || echo -e "${YELLOW}⚠️  apriltag 库未安装，将使用 OpenCV Aruco 替代${NC}"
python3 -c "import cv2.aruco" 2>/dev/null && echo -e "${GREEN}✅ OpenCV Aruco 可用${NC}" || echo -e "${YELLOW}⚠️  OpenCV Aruco 不可用${NC}"

# 检查 SLAM Toolbox
if [ "$USE_SLAM" = true ]; then
    dpkg -l | grep ros-humble-slam-toolbox &> /dev/null && \
        echo -e "${GREEN}✅ SLAM Toolbox 已安装${NC}" || \
        echo -e "${YELLOW}⚠️  SLAM Toolbox 未安装: sudo apt install ros-humble-slam-toolbox${NC}"
fi

echo ""
echo -e "${BLUE}============================================================${NC}"
echo -e "${BLUE}   配置:${NC}"
echo -e "   RViz:    ${USE_RVIZ}"
echo -e "   SLAM:    ${USE_SLAM}"
echo -e "   任务节点: ${USE_TASKS}"
echo -e "   模式:    $([ "$MANUAL_MODE" = true ] && echo '手动' || echo '自动')"
echo -e "${BLUE}============================================================${NC}"
echo ""

# 构建 launch 参数
LAUNCH_ARGS=""
if [ "$USE_RVIZ" = false ]; then
    LAUNCH_ARGS="$LAUNCH_ARGS rviz:=false"
fi
if [ "$USE_SLAM" = false ]; then
    LAUNCH_ARGS="$LAUNCH_ARGS slam:=false"
fi
if [ "$USE_TASKS" = false ]; then
    LAUNCH_ARGS="$LAUNCH_ARGS tasks:=false"
fi

# 启动仿真环境
echo -e "${GREEN}🚀 启动仿真环境...${NC}"
ros2 launch competition_tasks competition_bringup.launch.py $LAUNCH_ARGS

# 如果手动模式，提示用户操作
if [ "$MANUAL_MODE" = true ]; then
    echo ""
    echo -e "${YELLOW}============================================================${NC}"
    echo -e "${YELLOW}   手动模式：仿真环境已启动${NC}"
    echo -e "${YELLOW}   使用 teleop 控制车辆:${NC}"
    echo -e "   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/rescue_vehicle/cmd_vel"
    echo -e "${YELLOW}============================================================${NC}"
fi

echo -e "${GREEN}✅ 仿真启动完成${NC}"
