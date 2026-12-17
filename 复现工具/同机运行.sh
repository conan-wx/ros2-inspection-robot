#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
if [ ! -r /opt/ros/humble/setup.bash ]; then
    printf '%s\n' '请在 ROS 2 Humble 环境运行；Linux 命令见说明文档/巡检仿真.md。' >&2
    exit 2
fi
source /opt/ros/humble/setup.bash
colcon build --base-paths 程序源码 --packages-select inspection_patrol
source install/setup.bash
unset ROS_LOCALHOST_ONLY
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/复现工具/同机共享内存.xml"
exec ros2 launch inspection_patrol patrol.launch.py "$@"
