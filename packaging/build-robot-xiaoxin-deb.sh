#!/usr/bin/env bash
# Package a tested colcon --merge-install tree.  It never copies build/.
set -Eeuo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
INSTALL_BASE="${INSTALL_BASE:-${ROOT}/install}"
OUTDIR="${ROOT}/packaging/out"
VERSION="${VERSION:-$(sed -n 's/^Version:[[:space:]]*//p' "${ROOT}/VERSION" | head -n1)}"
ARCH="$(dpkg-architecture -qDEB_HOST_ARCH)"
STAGE="$(mktemp -d "${TMPDIR:-/tmp}/robot-xiaoxin-deb.XXXXXX")"
PKGROOT="${STAGE}/pkg"
trap 'rm -rf "${STAGE}"' EXIT

die() { echo "错误: $*" >&2; exit 1; }
for command in dpkg-deb dpkg-architecture dpkg-query dpkg-shlibdeps file ldd; do
  command -v "${command}" >/dev/null || die "缺少 ${command}"
done
[[ -f /opt/ros/humble/setup.bash ]] || die "打包机必须安装 ROS 2 Humble"
[[ -d "${INSTALL_BASE}" ]] || die "找不到 install: ${INSTALL_BASE}"
[[ -d "${ROOT}/maps" ]] || die "找不到地图目录: ${ROOT}/maps"
if find "${INSTALL_BASE}" -type l -print -quit | grep -q .; then
  die "${INSTALL_BASE} 含符号链接。请先在机器人上执行 colcon build --merge-install。"
fi
for package in serial yesense_interface yesense_std_ros2; do
  [[ -f "${INSTALL_BASE}/share/ament_index/resource_index/packages/${package}" ]] ||
    die "主 install 缺少 ${package}，请在 robot_xiaoxin_ws 中完成全量构建"
done
[[ -x "${INSTALL_BASE}/lib/yesense_std_ros2/yesense_node_publisher" ]] ||
  die "主 install 缺少 Yesense 可执行文件"

mkdir -p "${PKGROOT}/DEBIAN" \
  "${PKGROOT}/opt/robot-xiaoxin/install" \
  "${PKGROOT}/opt/robot-xiaoxin/factory/maps" \
  "${PKGROOT}/usr/lib/robot-xiaoxin" \
  "${PKGROOT}/usr/lib/sysctl.d" \
  "${PKGROOT}/usr/lib/udev/rules.d" \
  "${PKGROOT}/lib/systemd/system" \
  "${PKGROOT}/etc/robot-xiaoxin"
cp -a "${INSTALL_BASE}/." "${PKGROOT}/opt/robot-xiaoxin/install/"
cp -a "${ROOT}/maps/." "${PKGROOT}/opt/robot-xiaoxin/factory/maps/"
install -m 0755 "${ROOT}/packaging/start_robot_service.sh" \
  "${PKGROOT}/usr/lib/robot-xiaoxin/start_robot_service.sh"
install -m 0644 "${ROOT}/packaging/xiaoxin.service" \
  "${PKGROOT}/lib/systemd/system/xiaoxin.service"
install -m 0644 "${ROOT}/packaging/robot-xiaoxin.env" \
  "${PKGROOT}/etc/robot-xiaoxin/default.env"
install -m 0644 "${ROOT}/config/fastdds_tuning.xml" \
  "${PKGROOT}/etc/robot-xiaoxin/fastdds_tuning.xml"
install -m 0644 "${ROOT}/packaging/99-zz-robot-dds.conf" \
  "${PKGROOT}/usr/lib/sysctl.d/99-zz-robot-dds.conf"
install -m 0644 "${ROOT}/packaging/70-xiaoxin-yesense.rules" \
  "${PKGROOT}/usr/lib/udev/rules.d/70-xiaoxin-yesense.rules"

RUNTIME_ROOT="${PKGROOT}/opt/robot-xiaoxin"
RUNTIME_LIB_DIR="${RUNTIME_ROOT}/install/lib"
# Keep runtime libraries installed by hand (for example libserial) with the
# package. dpkg-shlibdeps cannot express a dependency for a library that no
# Debian package owns.
while :; do
  copied=0
  while IFS= read -r -d '' elf; do
    ldd_output="$(LD_LIBRARY_PATH="${RUNTIME_LIB_DIR}:/opt/ros/humble/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}" ldd "${elf}")"
    grep -q 'not found' <<<"${ldd_output}" && die "未解析动态库: ${elf}\n${ldd_output}"
    while IFS= read -r library; do
      [[ -n "${library}" && -f "${library}" ]] || continue
      [[ "${library}" == "${PKGROOT}"/* ]] && continue
      real_library="$(readlink -f "${library}")"
      if dpkg-query -S "${library}" >/dev/null 2>&1 || \
        dpkg-query -S "${real_library}" >/dev/null 2>&1; then
        continue
      fi
      destination="${RUNTIME_LIB_DIR}/$(basename -- "${library}")"
      if [[ -e "${destination}" ]]; then
        cmp -s "${real_library}" "${destination}" || die "同名的未管理动态库冲突: ${library}"
      else
        echo "随包携带未管理动态库: ${library}"
        cp -L "${library}" "${destination}"
        copied=1
      fi
    done < <(awk '$2 == "=>" && $3 ~ /^\// {print $3}' <<<"${ldd_output}")
  done < <(find "${RUNTIME_ROOT}" -type f -print0 |
    while IFS= read -r -d '' path; do
      file -b "${path}" | grep -q 'ELF' && printf '%s\0' "${path}"
    done)
  ((copied)) || break
done

mkdir -p "${STAGE}/debian"
cat > "${STAGE}/debian/control" <<'EOF'
Source: robot-xiaoxin
Section: misc
Priority: optional
Maintainer: Xiaoxin Team <maintainer@local>
Standards-Version: 4.6.0

Package: robot-xiaoxin
Architecture: any
Depends: ${shlibs:Depends}
Description: temporary metadata for dependency discovery
 dependency discovery only
EOF
mapfile -d '' ELF_FILES < <(
  find "${RUNTIME_ROOT}" -type f -print0 |
    while IFS= read -r -d '' path; do
      file -b "${path}" | grep -q 'ELF' && printf '%s\0' "${path}"
    done
)
SHLIB_DEPS=""
if ((${#ELF_FILES[@]})); then
  SHLIB_DEPS="$(cd "${STAGE}" && dpkg-shlibdeps --ignore-missing-info -O \
    -l"${RUNTIME_LIB_DIR}" \
    "${ELF_FILES[@]}" 2>/dev/null |
    sed -n 's/^shlibs:Depends=//p' | paste -sd, -)"
fi

RUNTIME_DEPS='ros-humble-ros-base, ros-humble-navigation2, ros-humble-nav2-bringup, ros-humble-robot-localization, ros-humble-realsense2-camera, ros-humble-rosbridge-suite, ros-humble-tf2-ros, ros-humble-pcl-conversions, ros-humble-rclcpp-components, python3-yaml, python3-numpy, python3-requests, python3-pil, libpcap0.8, adduser, udev'
[[ -z "${SHLIB_DEPS}" ]] || RUNTIME_DEPS+=", ${SHLIB_DEPS}"
cat > "${PKGROOT}/DEBIAN/control" <<EOF
Package: robot-xiaoxin
Version: ${VERSION:-0.0.0}
Section: misc
Priority: optional
Architecture: ${ARCH}
Maintainer: Xiaoxin Team <maintainer@local>
Depends: ${RUNTIME_DEPS}
Description: Xiaoxin robot runtime for ROS 2 Humble
 Complete tested ROS workspace and systemd service for a Xiaoxin robot.
EOF
printf '%s\n' /etc/robot-xiaoxin/default.env > "${PKGROOT}/DEBIAN/conffiles"
cat > "${PKGROOT}/DEBIAN/postinst" <<'EOF'
#!/bin/sh
set -e
if ! getent passwd robot >/dev/null; then
  adduser --system --group --home /var/lib/robot-xiaoxin --no-create-home robot
fi
for group in dialout video plugdev; do
  getent group "$group" >/dev/null && adduser robot "$group" || true
done
if command -v udevadm >/dev/null 2>&1; then
  udevadm control --reload-rules || true
  udevadm trigger --subsystem-match=tty || true
fi
install -d -o robot -g robot -m 0750 /var/lib/robot-xiaoxin/maps /var/lib/robot-xiaoxin/state /var/log/robot-xiaoxin
if [ -z "$(find /var/lib/robot-xiaoxin/maps -mindepth 1 -maxdepth 1 -print -quit)" ]; then
  cp -a /opt/robot-xiaoxin/factory/maps/. /var/lib/robot-xiaoxin/maps/
  chown -R robot:robot /var/lib/robot-xiaoxin/maps
fi
if [ -d /run/systemd/system ]; then
  systemctl daemon-reload
  systemctl enable xiaoxin.service >/dev/null
fi
EOF
chmod 0755 "${PKGROOT}/DEBIAN/postinst"

mkdir -p "${OUTDIR}"
DEB="${OUTDIR}/robot-xiaoxin_${VERSION:-0.0.0}_${ARCH}.deb"
dpkg-deb --build "${PKGROOT}" "${DEB}"
dpkg-deb -f "${DEB}" Package Version Architecture Depends
dpkg-deb -c "${DEB}" >/dev/null
sha256sum "${DEB}"
echo "完成: ${DEB}"
