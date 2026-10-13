# RK3588 Mali GPU 启用与查询

本文适用于机器人的 RK3588 板（`user@192.168.42.1`，Ubuntu 22.04，内核 `5.10.198-rt89`）。2026-10-12 实测：原系统由 `llvmpipe` 软件渲染；安装 `libmali` 后可通过 GBM 调用 Mali；安装配套 Panfork Mesa 后，WebKitGTK 的渲染器为 `Mali-G610 (Panfrost)`。以下命令默认在机器人板端执行；下载和传输部分在本机执行。

## 1. 安装前检查

```bash
uname -m
tr -d '\0' < /proc/device-tree/gpu@fb000000/status; echo
readlink -f /sys/class/misc/mali0/device/driver
ls -l /dev/mali0 /dev/dri/renderD128
dmesg | grep -E 'Kernel DDK version|Probed as mali0' | tail
```

本板应分别看到 `aarch64`、`okay`、`/sys/bus/platform/drivers/mali`、`/dev/mali0`，以及内核 DDK `g18p0-01eac0`。若设备树不是 `okay` 或没有 `/dev/mali0`，应先使用板卡厂商匹配当前内核的设备树和 Mali 内核驱动；安装用户态库不能代替这一步。`renderD128` 在本板对应显示子系统，`renderD129` 对应 NPU，不要用后者做 GPU 查询。

## 2. 驱动下载与安装

本板实测可用的用户态包：`libmali-valhall-g610-g13p0-x11-wayland-gbm_1.9-1_arm64.deb`。它包含 `libmali`、EGL/GLES/GBM 库及 `mali_csffw.bin` 固件。包名中的 `g13p0` 是用户态库版本；本板实测可与 `g18p0-01eac0` 内核驱动配合使用。

- [发布页](https://github.com/tsukumijima/libmali-rockchip/releases/tag/v1.9-1-2d267b0)
- [deb 直接下载地址](https://github.com/tsukumijima/libmali-rockchip/releases/download/v1.9-1-2d267b0/libmali-valhall-g610-g13p0-x11-wayland-gbm_1.9-1_arm64.deb)
- 本次安装文件的 SHA-256：`147c3011e6cd5ac9c5e07fc2785db0ceb2d4956a530da795cbfd19d072fcf446`

在可访问 GitHub 的本机下载，再传到机器人：

```bash
curl -fL -o /tmp/libmali-valhall-g610-g13p0-x11-wayland-gbm_1.9-1_arm64.deb \
  https://github.com/tsukumijima/libmali-rockchip/releases/download/v1.9-1-2d267b0/libmali-valhall-g610-g13p0-x11-wayland-gbm_1.9-1_arm64.deb
echo '147c3011e6cd5ac9c5e07fc2785db0ceb2d4956a530da795cbfd19d072fcf446  /tmp/libmali-valhall-g610-g13p0-x11-wayland-gbm_1.9-1_arm64.deb' | sha256sum -c -
scp /tmp/libmali-valhall-g610-g13p0-x11-wayland-gbm_1.9-1_arm64.deb user@192.168.42.1:/tmp/
```

在机器人板端先模拟安装，确认变更清单，再安装：

```bash
apt-get -s install /tmp/libmali-valhall-g610-g13p0-x11-wayland-gbm_1.9-1_arm64.deb
sudo apt-get install /tmp/libmali-valhall-g610-g13p0-x11-wayland-gbm_1.9-1_arm64.deb
```

本次模拟结果只有上述一个新包，无其他依赖需要安装，也未卸载或升级现有包。如果其他系统的模拟结果不同，应先核对清单。安装完成后可删除两端 `/tmp` 中的 deb。

## 3. 配置检查

此 deb 自动写入以下文件：

| 路径 | 内容或作用 |
| --- | --- |
| `/etc/ld.so.conf.d/00-aarch64-mali.conf` | 默认将 `/usr/lib/aarch64-linux-gnu/mali` 加入全局动态库搜索路径 |
| `/lib/firmware/mali_csffw.bin` | Mali CSF 固件 |
| `/etc/OpenCL/vendors/mali.icd` | 指向 `libmali.so.1`；仅表示 ICD 文件已配置，不代表已验证 OpenCL 应用 |

在机器人上查询配置及库解析结果：

```bash
dpkg-query -W libmali-valhall-g610-g13p0-x11-wayland-gbm
cat /etc/ld.so.conf.d/00-aarch64-mali.conf
cat /etc/OpenCL/vendors/mali.icd
ls -l /lib/firmware/mali_csffw.bin
ldconfig -p | grep -E 'libEGL.so.1|libGLESv2.so.2|libgbm.so.1'
```

本板运行 X11 桌面。实测将 Mali 库设为全局首选后，新启动的 `robot` 的 WebKit 子进程报 `Could not create default EGL display: EGL_NOT_INITIALIZED`；Mali EGL 在当前 X11 会话中初始化失败。为保留桌面可用性，已注释上述配置文件中的 Mali 路径并执行 `sudo ldconfig`，使普通图形程序继续加载 Mesa。当前配置为：

```text
# X11 桌面暂用 Mesa EGL；Mali GBM 程序按需指定库路径
# /usr/lib/aarch64-linux-gnu/mali
```

如需在同型号板上修复相同问题，注释该路径后执行 `sudo ldconfig`，再重启受影响的图形程序；不必卸载驱动或重启机器人。`ldconfig -p` 中 EGL/GLES/GBM 的首选路径此时应为 `/lib/aarch64-linux-gnu/`。需要 Mali 的 GBM 程序可单独设置 `LD_LIBRARY_PATH=/usr/lib/aarch64-linux-gnu/mali`。

## 4. 查询是否真正使用 GPU

仅有 `/dev/mali0` 或 `libmali` 还不能证明应用在使用 GPU。当前 X11 会话不能使用这套 Mali EGL，但 GBM 可以。在机器人板端运行以下命令，显式选择 Mali 库并通过 GBM 创建 EGL/OpenGL ES 上下文；只使用系统自带的 Python 3：

```bash
LD_LIBRARY_PATH=/usr/lib/aarch64-linux-gnu/mali python3 - <<'PY'
import ctypes
import os

egl = ctypes.CDLL('libEGL.so.1')
gles = ctypes.CDLL('libGLESv2.so.2')
gbm_lib = ctypes.CDLL('libgbm.so.1')
egl.eglGetProcAddress.argtypes = [ctypes.c_char_p]
egl.eglGetProcAddress.restype = ctypes.c_void_p
egl.eglInitialize.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int)]
egl.eglBindAPI.argtypes = [ctypes.c_uint]
egl.eglChooseConfig.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_void_p), ctypes.c_int, ctypes.POINTER(ctypes.c_int)]
egl.eglCreateContext.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(ctypes.c_int)]
egl.eglCreateContext.restype = ctypes.c_void_p
egl.eglMakeCurrent.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p]
egl.eglGetError.restype = ctypes.c_uint
gbm_lib.gbm_create_device.argtypes = [ctypes.c_int]
gbm_lib.gbm_create_device.restype = ctypes.c_void_p
gles.glGetString.argtypes = [ctypes.c_uint]
gles.glGetString.restype = ctypes.c_char_p

fd = os.open('/dev/dri/renderD128', os.O_RDWR)
gbm = gbm_lib.gbm_create_device(fd)
assert gbm, 'gbm_create_device failed'
proc = egl.eglGetProcAddress(b'eglGetPlatformDisplayEXT')
assert proc, 'eglGetPlatformDisplayEXT unavailable'
get_display = ctypes.CFUNCTYPE(ctypes.c_void_p, ctypes.c_uint, ctypes.c_void_p, ctypes.c_void_p)(proc)
display = get_display(0x31D7, gbm, None)
major, minor = ctypes.c_int(), ctypes.c_int()
assert egl.eglInitialize(display, ctypes.byref(major), ctypes.byref(minor)), hex(egl.eglGetError())
assert egl.eglBindAPI(0x30A0), hex(egl.eglGetError())
attrs = (ctypes.c_int * 3)(0x3040, 4, 0x3038)
config, count = ctypes.c_void_p(), ctypes.c_int()
assert egl.eglChooseConfig(display, attrs, ctypes.byref(config), 1, ctypes.byref(count)) and count.value, hex(egl.eglGetError())
context = egl.eglCreateContext(display, config, None, (ctypes.c_int * 3)(0x3098, 2, 0x3038))
assert context and egl.eglMakeCurrent(display, None, None, context), hex(egl.eglGetError())
print('Vendor:', gles.glGetString(0x1F00).decode())
print('Renderer:', gles.glGetString(0x1F01).decode())
print('Version:', gles.glGetString(0x1F02).decode())
os.close(fd)
PY
```

本板实测输出中的关键两行：

```text
Vendor: ARM
Renderer: Mali-G610
```

若显示 `llvmpipe`，仍在使用 CPU 软件渲染。上面的命令通过 `LD_LIBRARY_PATH` 单独验证专有 `libmali`；WebKitGTK 使用下一节的 Panfork Mesa。可用 `dmesg | grep -i 'mali.*firmware'` 检查固件是否加载。

## 5. WebKitGTK 使用 Mali 渲染

本板的专有 `libmali` 可通过 GBM 工作，但在当前 X11 会话中无法初始化 WebKit 所需的默认 EGL display（`EGL_NOT_INITIALIZED`）。只重启 `robot` 或切换同包的纯 X11 变体不能解决。经隔离测试，Panfork Mesa 可在当前内核上创建 Mali 上下文；实际安装后，系统自带 WebKitGTK 2.50.4 的诊断页显示 `Policy: always` 和 `GL_RENDERER: Mali-G610 (Panfrost)`。

### 5.1 下载与安装

软件来源：[Panfork Mesa PPA 的 Jammy arm64 包索引](https://ppa.launchpadcontent.net/jjriek/panfork-mesa/ubuntu/dists/jammy/main/binary-arm64/Packages.xz)。本次使用 Mesa 版本 `1:23.0.5-0ubuntu1~panfork~git221210.120202c6757~j3`，固件包版本 `1.0.4`。安装会替换 `libegl-mesa0`、`libgbm1`、`libgl1-mesa-dri`、`libglapi-mesa`、`libglx-mesa0`，新增 `mali-g610-firmware`，并移除 `libgl1-amber-dri`。先保存当前 Mesa 包的回退文件，再执行安装。

在可访问 PPA 的本机下载，并传到板端：

```bash
repo=https://ppa.launchpadcontent.net/jjriek/panfork-mesa/ubuntu
version=23.0.5-0ubuntu1~panfork~git221210.120202c6757~j3
mkdir -p /tmp/panfork-plan
for name in libegl-mesa0 libgbm1 libgl1-mesa-dri libglapi-mesa libglx-mesa0; do
  curl -fL "$repo/pool/main/m/mesa/${name}_${version}_arm64.deb" -o "/tmp/panfork-plan/${name}.deb"
done
curl -fL "$repo/pool/main/m/mali-g610-firmware/mali-g610-firmware_1.0.4_all.deb" -o /tmp/panfork-plan/firmware.deb
ssh user@192.168.42.1 'mkdir -p /tmp/panfork-plan'
scp /tmp/panfork-plan/*.deb user@192.168.42.1:/tmp/panfork-plan/
```

在板端备份当前包，并先模拟安装：

```bash
mkdir -p /tmp/panfork-rollback
(cd /tmp/panfork-rollback && apt-get download \
  libegl-mesa0=23.2.1-1ubuntu3.1~22.04.4 \
  libgbm1=23.2.1-1ubuntu3.1~22.04.4 \
  libgl1-mesa-dri=23.2.1-1ubuntu3.1~22.04.4 \
  libglapi-mesa=23.2.1-1ubuntu3.1~22.04.4 \
  libglx-mesa0=23.2.1-1ubuntu3.1~22.04.4 \
  libgl1-amber-dri=21.3.9-0ubuntu1~22.04.2)
apt-get -s install /tmp/panfork-plan/*.deb
```

该固件包的安装脚本对 `g18p0` 会暂时错误地选用 `g15p0`；先单独安装固件，再立即运行包内的 `set-mali-firmware.sh` 切回 `g18p0`。本板验证的固件 SHA-256 为 `122f1ecc14d2de0fe93fc025f8c77e4531abd004fa172ffe69e40cd7d15d5c66`：

```bash
sudo apt-get install -y --no-install-recommends /tmp/panfork-plan/firmware.deb
sudo /usr/bin/set-mali-firmware.sh
sha256sum /lib/firmware/mali_csffw.bin
sudo apt-get install -y --no-install-recommends /tmp/panfork-plan/lib*.deb
```

保留 `/etc/ld.so.conf.d/00-aarch64-mali.conf` 中注释掉的 Mali 路径，让 WebKitGTK 使用 Panfork Mesa。当前系统未添加 PPA 到 apt 源；软件包由上述 deb 安装。

### 5.2 查询与验收

板端已有 WebKitGTK 测试程序，可短时打开诊断页并自动退出：

```bash
timeout 12 env DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority \
  /usr/lib/aarch64-linux-gnu/webkit2gtk-4.1/MiniBrowser webkit://gpu/stdout \
  > /tmp/panfork-webkit-check.log 2>&1 || true
grep -E '"Policy"|"Renderer"|"GL_RENDERER"|"GL_VENDOR"' /tmp/panfork-webkit-check.log | head
sudo fuser -v /dev/mali0
systemctl is-active xiaoxin.service
```

本板实测 `Policy: always`、`GL_RENDERER: Mali-G610 (Panfrost)`。重启后的 `robot` 与 `eye-app` 及其 WebKit 子进程均打开 `/dev/mali0`，两块屏幕的窗口恢复正常。诊断页同时显示 `DMABuf (Supported buffers: Shared Memory)`；当前 Xorg 仍是软件渲染，不能把 WebKit 已使用 GPU 等同于整个桌面完成硬件加速。

若界面异常，可使用板端已保存的原 Mesa 包回退。2026-10-12 实测回退模拟只会降级上述 5 个 Mesa 包并恢复 `libgl1-amber-dri`，不会卸载其他组件：

```bash
apt-get -s install --allow-downgrades /home/user/gpu-mesa-rollback-2026-10-12/*.deb
sudo apt-get install -y --allow-downgrades /home/user/gpu-mesa-rollback-2026-10-12/*.deb
```

同目录还保存了原始 `g18p0` 固件 `mali_csffw.bin`。回退 Mesa 时可保留已安装的固件包，不要在未恢复固件文件前移除它。
