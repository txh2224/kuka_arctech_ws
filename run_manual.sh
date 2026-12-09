#!/usr/bin/env bash
set -eo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

if [[ -z "${ROS_DISTRO:-}" ]]; then
  source /opt/ros/humble/setup.bash
fi

if [[ ! -f "install/setup.bash" ]]; then
  echo "未找到 install/setup.bash，请先运行 ./build.sh 编译工作区。" >&2
  exit 1
fi
source install/setup.bash

exec ros2 launch kuka_arctech_adapter kuka_arctech_adapter.launch.py transport_mode:=manual "$@"
