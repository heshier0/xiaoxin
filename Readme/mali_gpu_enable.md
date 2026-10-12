# RK3588 Mali GPU 启用与查询

本文适用于机器人的 RK3588 板（`user@192.168.42.1`，Ubuntu 22.04，内核 `5.10.198-rt89`）。2026-10-12 实测：内核已识别 Mali-G610，但安装用户态驱动前，OpenGL ES 使用 CPU 上的 `llvmpipe`；安装后通过 GBM 查询到 `Mali-G610`。以下命令默认在机器人板端执行；下载和传输部分在本机执行。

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

此 deb 自动写入以下配置，无须手工替换系统的 Mesa 库：

| 路径 | 内容或作用 |
| --- | --- |
| `/etc/ld.so.conf.d/00-aarch64-mali.conf` | 将 `/usr/lib/aarch64-linux-gnu/mali` 加入动态库搜索路径 |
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

`ldconfig -p` 中这些库的首选路径应为 `/usr/lib/aarch64-linux-gnu/mali/`。安装时已运行 `ldconfig`；如果配置文件存在但缓存尚未更新，再执行 `sudo ldconfig`。本板无需修改设备树，也无需重启。

## 4. 查询是否真正使用 GPU

仅有 `/dev/mali0` 或 `libmali` 还不能证明应用在使用 GPU。机器人当前没有 X11/Wayland 图形会话，应经 GBM 创建 EGL/OpenGL ES 上下文。在机器人板端运行以下命令，使用系统自带的 Python 3，不需安装测试软件：

```bash
python3 - <<'PY'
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

若显示 `llvmpipe`，仍在使用 CPU 软件渲染。若直接对默认 EGL display 调用 `eglInitialize` 得到 `0x3001`，应先确认当前是否为无图形会话的 TTY，并使用上面的 GBM 方法验证。可用 `dmesg | grep -i 'mali.*firmware'` 检查固件是否在首次创建上下文时加载。GPU 驱动可用只表示应用具备调用它的条件；具体应用仍需使用 EGL/OpenGL ES、OpenCL 等对应接口。
