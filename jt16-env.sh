#!/bin/bash
# Source from Bash. Use the active distribution or a single standard installation.
jt16_load_ros() {
    local distro="${ROS_DISTRO:-}" candidate
    if [[ -z "$distro" ]]; then
        for candidate in jazzy humble; do
            [[ -r /opt/ros/$candidate/setup.bash ]] || continue
            if [[ -n "$distro" ]]; then
                echo '检测到两个版本。请先在新终端中选择一个版本，例如 source /opt/ros/jazzy/setup.bash 或 source /opt/ros/humble/setup.bash。' >&2
                return 1
            fi
            distro="$candidate"
        done
    fi
    if [[ "$distro" != jazzy && "$distro" != humble ]] || [[ ! -r /opt/ros/$distro/setup.bash ]]; then
        echo '请确认 /opt/ros 下有 jazzy 或 humble，并且终端未加载其他版本。' >&2
        return 1
    fi
    source "/opt/ros/$distro/setup.bash" || return 1
    if [[ "$ROS_DISTRO" != "$distro" ]]; then
        echo 'ROS 环境加载失败。请打开新终端重试。' >&2
        return 1
    fi
    if [[ "$distro" == humble ]]; then
        unset ROS_AUTOMATIC_DISCOVERY_RANGE
        export ROS_LOCALHOST_ONLY=1
    else
        unset ROS_LOCALHOST_ONLY
        export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    fi
    echo "JT16 · ROS 2 $distro"
}
jt16_load_ros
