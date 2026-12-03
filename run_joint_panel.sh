#!/usr/bin/env bash
set -eo pipefail

repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$repo/scripts/joint_local_config.sh"
joint_load_local_config "$repo"
workspace="${JOINT_WS:-$(cd -- "$repo/../.." && pwd)}"
ros_setup="${JOINT_ROS_SETUP:-/opt/ros/humble/setup.bash}"
workspace_setup="$workspace/install/local_setup.bash"
for setup in "$ros_setup" "$workspace_setup"; do
    if [[ ! -r "$setup" ]]; then
        printf '未找到 ROS 2 环境脚本 %s，请先运行项目中的 ./build_joint.sh。\n' "$setup" >&2
        exit 1
    fi
    source "$setup"
done

python="${JOINT_PYTHON:-${XDG_DATA_HOME:-$HOME/.local/share}/liv_handhold/venv/bin/python}"
if [[ -z "${JOINT_PYTHON:-}" && ! -x "$python" ]]; then
    python=python3
fi
if ! "$python" -c 'import flask, ament_index_python' >/dev/null; then
    printf '请先运行 ./build_joint.sh 准备 Python 环境，或用 JOINT_PYTHON 指定解释器。\n' >&2
    exit 1
fi

if ! prefix="$(ros2 pkg prefix joint_capture)"; then
    printf '未找到 joint_capture，请先运行 ./build_joint.sh。\n' >&2
    exit 1
fi
if [[ ! -x "$prefix/lib/joint_capture/x5_live_ros" ]]; then
    printf '未找到 X5 采集程序，请设置 INSTA360_SDK_DIR 并重新构建 joint_capture。\n' >&2
    exit 1
fi

export ROS_DOMAIN_ID="${JOINT_ROS_DOMAIN_ID:-41}"
export ROS_LOCALHOST_ONLY=1
exec "$python" -B "$prefix/share/joint_capture/panel/joint_server.py"
