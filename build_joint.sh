#!/usr/bin/env bash
# Prepare the Python environment and build the local recording workspace.
set -eo pipefail
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$repo/scripts/joint_local_config.sh"
joint_load_local_config "$repo"
workspace="${JOINT_WS:-$(cd -- "$repo/../.." && pwd)}"
fail() { printf '准备失败：%s\n' "$*" >&2; exit 1; }
[[ "$(basename -- "$(dirname -- "$repo")")" == src ]] || fail '请将项目放在 <工作空间>/src/LIV_handhold 中，再运行此脚本。'
ros_setup="${JOINT_ROS_SETUP:-/opt/ros/humble/setup.bash}"
[[ -r "$ros_setup" ]] || fail "未找到 $ros_setup，请先按 README 安装 ROS 2 Humble。"
source "$ros_setup"
[[ "$ROS_DISTRO" == humble ]] || fail '当前仅验证 ROS 2 Humble。'
for tool in colcon cmake pkg-config g++ /usr/bin/python3; do
    command -v "$tool" >/dev/null || fail "缺少 $tool，请先安装 README 中的构建依赖。"
done
pkg-config --exists libavcodec libavutil libswscale opencv4 || fail '缺少 FFmpeg 或 OpenCV 开发库，请安装 README 中的构建依赖。'
for package in ament_cmake_auto cv_bridge pcl_conversions rosbag2_cpp rosbag2_storage_mcap mcap_vendor rosidl_default_generators; do
    ros2 pkg prefix "$package" >/dev/null 2>&1 || fail "缺少 ROS 包 $package，请安装 README 中的构建依赖。"
done

# Explicit environment variables win; reuse SDK paths from an earlier build.
cache_path() {
    local key="$1" line
    [[ -r "$workspace/build/joint_capture/CMakeCache.txt" ]] || return 0
    while IFS= read -r line; do
        if [[ "$line" == "$key":*=* ]]; then printf '%s' "${line#*=}"; return; fi
    done < "$workspace/build/joint_capture/CMakeCache.txt"
}
INSTA360_SDK_DIR="${INSTA360_SDK_DIR:-$(cache_path INSTA360_SDK_DIR)}"
MVS_ROOT="${MVS_ROOT:-$(cache_path MVS_ROOT)}"
LIVOX_SDK_ROOT="${LIVOX_SDK_ROOT:-$(cache_path LIVOX_SDK_ROOT)}"
INSTA360_SDK_DIR="${INSTA360_SDK_DIR:-$HOME/sdk/CameraSDK}"
MVS_ROOT="${MVS_ROOT:-/opt/MVS}"
LIVOX_SDK_ROOT="${LIVOX_SDK_ROOT:-/usr/local}"
[[ -r "$INSTA360_SDK_DIR/include/camera/camera.h" && -r "$INSTA360_SDK_DIR/lib/libCameraSDK.so" ]] || fail "INSTA360_SDK_DIR=$INSTA360_SDK_DIR 无效，应指向包含 include/ 和 lib/libCameraSDK.so 的 CameraSDK 目录。"
[[ -r "$MVS_ROOT/include/MvCameraControl.h" ]] || fail "MVS_ROOT=$MVS_ROOT 中缺少 include/MvCameraControl.h。"
[[ -r "$MVS_ROOT/lib/64/libMvCameraControl.so" || -r "$MVS_ROOT/lib/libMvCameraControl.so" ]] || fail "MVS_ROOT=$MVS_ROOT 中缺少 MVS x86_64 动态库。"
[[ -r "$LIVOX_SDK_ROOT/include/livox_lidar_api.h" && -r "$LIVOX_SDK_ROOT/lib/liblivox_lidar_sdk_shared.so" ]] || fail "LIVOX_SDK_ROOT=$LIVOX_SDK_ROOT 应为已安装 Livox SDK2 的前缀目录。"
INSTA360_SDK_DIR="$(realpath -- "$INSTA360_SDK_DIR")"
MVS_ROOT="$(realpath -- "$MVS_ROOT")"
LIVOX_SDK_ROOT="$(realpath -- "$LIVOX_SDK_ROOT")"

venv="${XDG_DATA_HOME:-$HOME/.local/share}/liv_handhold/venv"
if [[ -n "${JOINT_PYTHON:-}" ]]; then
    python="$JOINT_PYTHON"
else
    [[ -x "$venv/bin/python" ]] || /usr/bin/python3 -m venv "$venv" || fail '无法创建 Python 环境，请安装 python3-venv。'
    python="$venv/bin/python"
fi
# Reuse a working environment, including older deployments created without pip.
if ! "$python" -c 'from flask import Flask; from importlib.metadata import version; assert (2, 2) <= tuple(map(int, version("Flask").split(".")[:2])) < (4, 0)' >/dev/null 2>&1; then
    "$python" -m pip --version >/dev/null 2>&1 || "$python" -m ensurepip --upgrade || fail 'Python 环境缺少 pip，请安装 python3-venv 后重试。'
    "$python" -m pip install -r "$repo/joint_capture/requirements.txt"
fi
"$python" -c 'import flask, ament_index_python' || fail 'Python 环境无法导入面板依赖。'
printf '工作空间：%s\nInsta360 SDK：%s\nMVS SDK：%s\nLivox SDK2：%s\n' "$workspace" "$INSTA360_SDK_DIR" "$MVS_ROOT" "$LIVOX_SDK_ROOT"
layout=(--merge-install)
if [[ -r "$workspace/install/.colcon_install_layout" ]] && [[ "$(cat "$workspace/install/.colcon_install_layout")" == isolated ]]; then
    layout=()
fi
cd -- "$workspace"
colcon build "${layout[@]}" --base-paths "$repo" --packages-up-to joint_capture --cmake-args \
    -DCMAKE_BUILD_TYPE=Release -DINSTA360_SDK_DIR="$INSTA360_SDK_DIR" \
    -DMVS_ROOT="$MVS_ROOT" -DLIVOX_SDK_ROOT="$LIVOX_SDK_ROOT"
source "$workspace/install/local_setup.bash"
prefix="$(ros2 pkg prefix joint_capture)"
[[ -x "$prefix/lib/joint_capture/joint_recorder" && -x "$prefix/lib/joint_capture/x5_live_ros" ]] || fail '未找到完整的联录程序。'
printf '\n准备完成。在项目目录执行 ./run_joint_panel.sh，然后打开 http://127.0.0.1:8765\n'
