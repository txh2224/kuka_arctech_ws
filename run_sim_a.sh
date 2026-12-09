#!/usr/bin/env bash
set -eo pipefail

CALLER_PWD="$(pwd)"
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" || "${1:-}" == "-l" || "${1:-}" == "--list" ]]; then
  echo "用法:"
  echo "  ./run_sim_a.sh                                  # 默认发送 job_8steps_demo.json"
  echo "  ./run_sim_a.sh <job_file> [launch参数...]        # 指定预设文件名或 JSON 路径"
  echo "  ./run_sim_a.sh job_file:=<job_file> [参数...]   # 原生 ros2 launch 参数写法"
  echo ""
  echo "内置预设任务 (src/sim_A/config/):"
  for f in src/sim_A/config/*.json; do
    [[ -e "$f" ]] && echo "  - $(basename "$f")"
  done
  exit 0
fi

if [[ -z "${ROS_DISTRO:-}" ]]; then
  source /opt/ros/humble/setup.bash
fi

if [[ ! -f "install/setup.bash" ]]; then
  echo "未找到 install/setup.bash，请先运行 ./build.sh 编译工作区。" >&2
  exit 1
fi
source install/setup.bash

LAUNCH_ARGS=()
if [[ $# -ge 1 && "$1" != -* && "$1" != *":="* ]]; then
  JOB_ARG="$1"
  shift
  if [[ -f "${CALLER_PWD}/${JOB_ARG}" ]]; then
    JOB_ARG="$(realpath "${CALLER_PWD}/${JOB_ARG}")"
  elif [[ -f "${JOB_ARG}" ]]; then
    JOB_ARG="$(realpath "${JOB_ARG}")"
  fi
  LAUNCH_ARGS+=("job_file:=${JOB_ARG}")
fi
LAUNCH_ARGS+=("$@")

exec ros2 launch sim_A sim_a.launch.py "${LAUNCH_ARGS[@]}"
