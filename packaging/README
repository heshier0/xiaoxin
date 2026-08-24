robot_xiaoxin Debian 部署
=========================

发布包直接封装已经验证的 `colcon build --merge-install` 产物，不复制 `build/`，也拒绝
任何符号链接。`serial`、`yesense_interface` 和 `yesense_std_ros2` 均由主工作区构建，
不再依赖单独的 Yesense underlay。

构建环境
--------

必须在与目标机器人相同的 ARM64、Ubuntu 22.04、ROS 2 Humble 环境中构建。使用干净
终端，只加载 ROS 2，不要加载旧工作区：

```bash
bash --noprofile --norc
source /opt/ros/humble/setup.bash
cd /home/user/robot_xiaoxin_ws
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
```

使用独立目录生成发布构建，避免覆盖正在运行的 `install/`：

```bash
export RELEASE_VERSION=7.0.1
colcon --log-base "log-release-${RELEASE_VERSION}" build \
  --merge-install \
  --executor parallel \
  --parallel-workers 2 \
  --build-base "build-release-${RELEASE_VERSION}" \
  --install-base "install-release-${RELEASE_VERSION}" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

8 GiB 机器发生内存不足时，把 `--executor parallel --parallel-workers 2` 换成
`--executor sequential`。不要使用 `--symlink-install`。

验证与测试
----------

```bash
source "install-release-${RELEASE_VERSION}/local_setup.bash"
ros2 pkg prefix serial
ros2 pkg prefix yesense_interface
ros2 pkg prefix yesense_std_ros2
find "install-release-${RELEASE_VERSION}" -type l -print -quit

colcon --log-base "log-test-${RELEASE_VERSION}" test \
  --build-base "build-release-${RELEASE_VERSION}" \
  --install-base "install-release-${RELEASE_VERSION}" \
  --event-handlers console_direct+
colcon test-result \
  --test-result-base "build-release-${RELEASE_VERSION}" --verbose
```

前三个包应指向本次 `install-release-*`，`find` 应无输出。

打包
----

```bash
VERSION="${RELEASE_VERSION}" \
INSTALL_BASE="$PWD/install-release-${RELEASE_VERSION}" \
./packaging/build-robot-xiaoxin-deb.sh
```

产物为 `packaging/out/robot-xiaoxin_<版本>_arm64.deb`，包含主工作区 install、当前地图
快照、ROS 和系统依赖声明、systemd 服务、DDS/sysctl 配置及友导 IMU udev 规则。

直接安装
--------

目标机器人基础镜像必须预先配置 Ubuntu 和 ROS 2 Humble APT 源。APT 必须在解包 deb
之前解析依赖，因此 deb 本身不能为完全空白的系统添加 ROS 软件源。

```bash
curl -fL \
  "https://server/releases/robot-xiaoxin_${RELEASE_VERSION}_arm64.deb" \
  -o /tmp/robot-xiaoxin.deb
sudo apt update
sudo apt install -y /tmp/robot-xiaoxin.deb
```

必须使用 `apt`，不要单独使用 `dpkg -i`。安装完成后检查个体配置并显式启动机器人，
避免安装软件时意外驱动底盘：

```bash
sudoedit /etc/robot-xiaoxin/default.env
sudo systemctl start xiaoxin.service
sudo journalctl -u xiaoxin.service -f
```

服务以 `robot` 用户运行，并加入存在的 `dialout`、`video`、`plugdev` 组。友导 IMU 的
udev 规则由 deb 安装并自动重新加载。

地图、运行状态和日志分别位于 `/var/lib/robot-xiaoxin/maps`、
`/var/lib/robot-xiaoxin/state`、`/var/log/robot-xiaoxin`。地图只在首次安装时导入，升级
不会覆盖现场地图或状态。新机器人仍需由基础镜像完成 eth0/eth1/AP 网络配置；相机 USB
端口、激光序列号和标定参数不同的机器还需调整站点配置。
