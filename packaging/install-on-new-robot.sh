#!/usr/bin/env bash
# Usage: sudo ./install-on-new-robot.sh ./robot-xiaoxin_<version>_<arch>.deb
set -Eeuo pipefail
DEB="${1:?用法: sudo $0 ./robot-xiaoxin_<版本>_<架构>.deb}"
[[ -f "${DEB}" ]] || { echo "找不到 deb: ${DEB}" >&2; exit 1; }
. /etc/os-release
[[ "${ID}" == ubuntu && "${VERSION_CODENAME}" == jammy ]] || {
  echo "仅支持 Ubuntu 22.04 (Jammy) + ROS 2 Humble" >&2; exit 1;
}
apt-get update
apt-get install -y ca-certificates curl gnupg
if [[ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]]; then
  curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
fi
if [[ ! -f /etc/apt/sources.list.d/ros2.list ]]; then
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu ${VERSION_CODENAME} main" \
    > /etc/apt/sources.list.d/ros2.list
fi
apt-get update
apt-get install -y "${DEB}"
echo "安装完成。确认 /etc/robot-xiaoxin/default.env 后执行："
echo "  sudo systemctl start xiaoxin.service"
