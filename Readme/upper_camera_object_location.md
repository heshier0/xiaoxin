# 上相机深度图区域定位测试

当前定位依赖：导航模式下 `map→odom` 由 AMCL 发布；采集工具只要求查询到同一时刻的 `map→camera_upper_color_optical_frame` 与 `map→base_link`，并不要求启动 Cartographer。地图 tag JSON 必须与 AMCL 加载的 YAML/PGM 属于同一地图版本。

## 当前流程

当前没有目标识别算法，因此测试程序把深度图中人工选择的矩形区域当作“目标”。完整流程由两个工具组成：

```mermaid
flowchart LR
    A[上相机 RGB/对齐深度/内参] --> B[capture_upper_camera.py]
    T[同一时刻 map TF] --> B
    B --> C[color.png]
    B --> D[aligned_depth.png]
    B --> E[metadata.json]
    C --> F[upper_camera_region_test.py]
    D --> F
    E --> F
    M[maps/myfloor3.json] --> F
    F --> O[目标地图坐标/最近 tag/方向距离]
```

执行顺序：

1. `capture_upper_camera.py` 等待一组同步的 RGB、对齐深度和相机内参。
2. 按深度图时间戳查询 `map → camera_upper_color_optical_frame` 和 `map → base_link`。
3. 保存 RGB、原始深度图和位姿元数据。
4. `upper_camera_region_test.py` 打开深度图窗口，人工框选区域；无图形界面时使用 `--roi`。
5. 使用区域深度中位数计算三维点，换算到地图坐标。
6. 读取 `myfloor3.json`，找最近的可达 tag，计算目标相对 tag 的方向和距离。

## 采集工具

启动上相机、定位和 TF 后执行：

```bash
source /opt/ros/humble/setup.bash
python3 tools/capture_upper_camera.py \
  --output-dir /tmp/upper_capture
```

生成文件：

```text
/tmp/upper_capture/color.png
/tmp/upper_capture/aligned_depth.png
/tmp/upper_capture/metadata.json
```

默认话题为：

```text
/camera_upper/camera_upper/color/image_raw
/camera_upper/camera_upper/aligned_depth_to_color/image_raw
/camera_upper/camera_upper/color/camera_info
```

采集工具默认使用 `camera_upper_color_optical_frame` 作为对齐深度的坐标系。如实际 frame 名称不同，可指定：

```bash
python3 tools/capture_upper_camera.py \
  --output-dir /tmp/upper_capture \
  --camera-frame 实际的彩色光学坐标系
```

采集程序会等待 TF 到达；如果在等待时间内无法建立完整 TF 链，会输出错误并退出。可用 `--wait-sec` 调整等待时间。

## 区域测试工具

### 有图形界面

```bash
python3 tools/upper_camera_region_test.py \
  --capture-dir /tmp/upper_capture \
  --map-file maps/myfloor3.json
```

程序会显示深度图，使用鼠标拖拽选择区域，按回车确认，按 Esc 取消。

### 无图形界面

```bash
python3 tools/upper_camera_region_test.py \
  --capture-dir /tmp/upper_capture \
  --map-file maps/myfloor3.json \
  --roi 280,200,80,80
```

`--roi` 格式为 `x,y,width,height`，原点在图像左上角。也可以不使用 `--capture-dir`，直接指定：

```bash
python3 tools/upper_camera_region_test.py \
  --image /tmp/upper_capture/aligned_depth.png \
  --metadata /tmp/upper_capture/metadata.json \
  --map-file maps/myfloor3.json \
  --roi 280,200,80,80
```

输入深度图必须是单通道原始深度图，推荐 `16UC1 PNG`，单位为毫米；不能使用伪彩深度截图或 JPEG。

## 元数据

`capture_upper_camera.py` 自动生成 `metadata.json`。它不是固定文件：

- `camera_intrinsics` 通常固定，只要相机、分辨率和标定不变即可复用。
- `map_to_camera` 和 `map_to_base` 随机器人位置变化，必须使用拍照时刻的 TF。
- `request_id` 和 `timestamp_ns` 用于标识本次采集。

生成的关键字段如下：

```json
{
  "timestamp_ns": 1720000000000000000,
  "camera_frame": "camera_upper_color_optical_frame",
  "depth_encoding": "16UC1",
  "depth_scale": 0.001,
  "camera_intrinsics": {
    "fx": 606.914,
    "fy": 605.791,
    "cx": 326.475,
    "cy": 248.101
  },
  "map_to_camera": {
    "translation": {"x": 1.26, "y": -5.22, "z": 1.02},
    "rotation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
  },
  "map_to_base": {
    "translation": {"x": 1.20, "y": -5.22, "z": 0.0},
    "rotation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
  }
}
```

其中 `map_to_camera` 等价于 ROS：

```text
lookup_transform("map", "camera_upper_color_optical_frame", image_stamp)
```

`map_to_base` 等价于：

```text
lookup_transform("map", "base_link", image_stamp)
```

## 计算公式

### 深度区域

设人工选择区域为 `(x, y, width, height)`。程序从区域四周各裁去约 25%，只使用中央区域的有效深度：

```math
0.05m < depth < 10m
```

有效像素少于 9 个时返回错误；否则取中位数：

```math
Z_c = median(valid_depths)
```

这样可以降低区域边缘背景和深度空洞的影响。

### 像素到相机坐标

区域中心像素为：

```math
u = x + width / 2
v = y + height / 2
```

使用内参 `fx/fy/cx/cy` 投影到相机光学坐标系。光学坐标系约定为 X 向右、Y 向下、Z 向前：

```math
X_c = (u - c_x) Z_c / f_x
Y_c = (v - c_y) Z_c / f_y
Z_c = depth
```

### 相机坐标到地图坐标

`map_to_camera` 提供平移 `t` 和旋转矩阵 `R`：

```math
P_{map} = t + R P_{camera}
```

采集工具从 TF 得到四元数；计算工具先将四元数归一化并转换为 `R`。

### 物体到机器人距离

目标地图位置为 `(x_o, y_o)`，机器人地图位置为 `(x_b, y_b)`：

```math
d_{robot} = sqrt((x_o - x_b)^2 + (y_o - y_b)^2)
```

这是地图平面距离；`range_from_camera_m` 是相机到目标的深度距离。

### 最近 tag 和相对方向

对 `myfloor3.json` 中所有 `reachable != false` 的 tag 计算：

```math
d_{tag} = sqrt((x_o - x_t)^2 + (y_o - y_t)^2)
```

取 `d_tag` 最小的 tag。若 tag 朝向为 `theta`：

```math
dx = x_o - x_t
dy = y_o - y_t
forward = cos(theta) dx + sin(theta) dy
left = -sin(theta) dx + cos(theta) dy
bearing = atan2(left, forward)
```

程序按 45° 将 bearing 分类为前方、左前方、左侧、左后方、后方、右后方、右侧或右前方，同时返回数值偏移。

## 输出示例

```json
{
  "status": "success",
  "mode": "manual_depth_image_region",
  "request_id": "upper_1720000000000000000",
  "region_px": {"x": 280, "y": 200, "width": 80, "height": 80},
  "depth_valid_pixels": 1600,
  "object": {
    "range_from_camera_m": 1.82,
    "distance_from_robot_m": 1.64,
    "camera_position": {"x": 0.03, "y": 0.02, "z": 1.82},
    "map_position": {"x": 1.42, "y": -4.95, "z": 0.68}
  },
  "nearest_tag": {
    "tag": "tag_5",
    "tag_pose": {"x": 1.12, "y": -5.01, "theta": 0.0},
    "distance_from_tag_m": 0.31,
    "direction_from_tag": "front_left",
    "direction_from_tag_cn": "左前方",
    "bearing_from_tag_deg": 11.3,
    "forward_offset_m": 0.30,
    "left_offset_m": 0.06
  }
}
```

## 注意事项

1. 上相机必须启用彩色、深度和 `align_depth.enable: true`。
2. `camera_intrinsics` 必须匹配 RGB/深度分辨率和相机标定。
3. `map_to_camera` 和 `map_to_base` 必须来自图片采集时刻，不能使用很久以前或上传时刻的 TF。
4. 服务器或测试机器上的 `myfloor3.json` 必须与当前导航地图版本一致。
5. 当前流程不会识别区域中是否真的有目标，只验证深度、TF、地图和 tag 计算链路。
