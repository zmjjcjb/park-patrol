# 仅供公园巡游仿真项目子进程使用（完全隔离 ROS 域 78 与 Gazebo 端口 17978）
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export PATH="/opt/ros/humble/bin:/usr/bin:/bin:$PATH"
export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
source /usr/share/gazebo-11/setup.sh
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_IP=127.0.0.1
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=78
export GAZEBO_MASTER_URI=http://127.0.0.1:17978
export ROS_LOG_DIR="$ROOT/.logs/ros"
export GAZEBO_PLUGIN_PATH="$ROOT/build:${GAZEBO_PLUGIN_PATH:-}"
export PYTHONPATH="$ROOT/src:${PYTHONPATH:-}"
mkdir -p "$ROS_LOG_DIR"
