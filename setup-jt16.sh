#!/bin/bash
# One-time dependency and serial permission setup for standard Ubuntu ROS packages.
set -e
cd "$(dirname "$(readlink -f "$0")")"
if (( EUID == 0 )); then
    echo '请用普通用户运行 bash setup-jt16.sh。需要权限时脚本会调用 sudo。' >&2
    exit 1
fi
source ./jt16-env.sh
packages=(ros-"$ROS_DISTRO"-{rviz2,rviz-default-plugins,rclpy,sensor-msgs,geometry-msgs,std-msgs,rcl-interfaces,builtin-interfaces}
          python3-numpy python3-scipy python3-opencv python3-pil python3-serial fonts-noto-cjk psmisc)
missing=()
for pkg in "${packages[@]}"; do
    if [[ "$(dpkg-query -W -f='${Status}' "$pkg" 2>/dev/null)" != 'install ok installed' ]]; then
        missing+=("$pkg")
    fi
done
if (( ${#missing[@]} )); then
    echo "需要补装以下依赖：${missing[*]}"
    sudo apt-get update
    sudo apt-get install --no-remove "${missing[@]}"
fi
account=$(id -un)
if ! id -nG "$account" | grep -qw dialout; then
    echo "将 $account 加入 dialout 组以使用串口。"
    sudo usermod -aG dialout "$account"
fi
bash check-jt16.sh
if ! id -nG | grep -qw dialout; then
    echo '请注销 Ubuntu 桌面账号并重新登录，再连接雷达。仅关闭终端不会更新权限。'
else
    echo '准备完成。接好电源和两根 USB 线后运行 bash show-jt16-10hz.sh 即可。'
fi
