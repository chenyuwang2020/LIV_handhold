#!/usr/bin/env bash
# Shared by build_joint.sh and run_joint_panel.sh. Never overwrite local settings.
joint_load_local_config() {
    local joint_repo="$1" joint_key
    local joint_local_dir="$joint_repo/config/local"
    local -A joint_overrides=()
    # Explicit environment variables take precedence over the saved settings.
    for joint_key in "${!JOINT_@}" INSTA360_SDK_DIR MVS_ROOT LIVOX_SDK_ROOT; do
        if [[ -v "$joint_key" ]]; then
            joint_overrides["$joint_key"]="${!joint_key}"
        fi
    done
    (
        umask 077
        mkdir -p -- "$joint_local_dir"
        cp -n -- "$joint_repo/config/panel.env.example" "$joint_local_dir/panel.env"
        cp -n -- "$joint_repo/joint_capture/config/mid360.json" "$joint_local_dir/mid360.json"
        cp -n -- "$joint_repo/joint_capture/config/hik_trigger.yaml" "$joint_local_dir/hik_trigger.yaml"
    ) || return 1
    source "$joint_local_dir/panel.env" || return 1
    for joint_key in "${!joint_overrides[@]}"; do
        printf -v "$joint_key" '%s' "${joint_overrides[$joint_key]}"
    done
    for joint_key in "${!JOINT_@}" INSTA360_SDK_DIR MVS_ROOT LIVOX_SDK_ROOT; do
        if [[ -v "$joint_key" ]]; then
            export "$joint_key"
        fi
    done
    export JOINT_HIK_CONFIG="${JOINT_HIK_CONFIG:-$joint_local_dir/hik_trigger.yaml}"
    export JOINT_LIDAR_CONFIG="${JOINT_LIDAR_CONFIG:-$joint_local_dir/mid360.json}"
}
