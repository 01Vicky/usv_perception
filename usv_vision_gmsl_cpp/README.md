# usv_vision_gmsl_cpp

GMSL C++ 采集节点，支持 Miivii SDK 硬件时间戳，输出全分辨率、算法图、全景输入和内置 H.264。

## 功能

- Miivii GMSL SDK 硬件时间戳；
- 多相机硬件同步；
- `image_raw` 全分辨率；
- `image_algo` 640×512（YOLO）；
- `image_pano` 1280×1024 JPEG（全景）；
- 内置 H.264 / RTSP；
- 按订阅触发发布。

## 依赖

- NVIDIA Jetson（Xavier/Orin）；
- Miivii GMSL 相机和 SDK，安装在 `/opt/miivii/`；
- ROS 2 Humble；
- OpenCV 4、nlohmann-json、GStreamer 开发包。

```bash
sudo apt install ros-humble-cv-bridge libopencv-dev nlohmann-json3-dev
```

## 编译

```bash
cd <ws>
colcon build --packages-select usv_vision_gmsl_cpp
```

SDK 不存在时 CMake 跳过 C++ 节点。

## 配置

```text
config/gmsl_camera_cpp_front.yaml   # front
config/gmsl_camera_cpp_left.yaml    # left
config/gmsl_camera_cpp_right.yaml   # right
config/gmsl_camera_template.yaml    # 参数模板
config/gmsl_multi_sync.yaml         # 多相机同步
config/calib/                       # 原生内参，按序列号命名
```

`camera_info_url` 相对驱动包 share 解析：

```yaml
camera_info_url: "config/calib/42_140100141849.json"
```

## 启动

单相机：

```bash
ros2 launch usv_vision_gmsl_cpp gmsl_camera_cpp.launch.py
```

多相机独立进程：

```bash
ros2 launch usv_vision_gmsl_cpp gmsl_multi_camera.launch.py
```

多相机单进程硬件同步：

```bash
ros2 launch usv_vision_gmsl_cpp gmsl_sync_multi.launch.py
```

整链路（采集 + 识别 + 推流）：

```bash
ros2 launch usv_vision jetson_gmsl_full.launch.py \
  cameras:="['front','left','right']" \
  inference:=false \
  stream_mode:=internal
```

`jetson_gmsl_full.launch.py` 通过 `sensor_name` 选择本包的 camera YAML。

## 话题

```text
/sensors/camera/{sensor}/image_raw                # sensor_msgs/Image
/sensors/camera/{sensor}/camera_info
/sensors/camera/{sensor}/image_algo               # 640×512
/sensors/camera/{sensor}/camera_info_algo
/sensors/camera/{sensor}/image_pano               # 1280×1024
/sensors/camera/{sensor}/image_pano/compressed    # pano_transport=jpeg
/sensors/camera/{sensor}/camera_info_pano
/sensors/camera/{sensor}/frame_timing_json
/sensors/camera/{sensor}/driver_status
```

`image_pano` 只在有订阅者时生成。`image_algo` 在 `get_subscription_count()==0` 时不 resize、不发布。

## 分发参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `publish_only_when_subscribed` | `true` | 无订阅者不发图 |
| `enable_algo_stream` | `true` | 发布 `image_algo` |
| `algo_width` / `algo_height` | `640` / `512` | 算法图尺寸 |
| `algo_transport` | `raw` | `raw` / `jpeg` |
| `enable_pano_stream` | `false`（YAML 实船 `true`） | 发布 `image_pano` |
| `pano_width` / `pano_height` | `1280` / `1024` | 全景输入尺寸 |
| `pano_transport` | `jpeg` | `jpeg` / `raw` |
| `pano_jpeg_quality` | `95` | JPEG 质量 |

## 内置 H.264

由 `enable_internal_stream` 和 `stream_*` 参数控制；实船由 launch 的 `stream_mode:=internal` 下发：

| 参数 | 说明 |
|---|---|
| `stream_rtsp_url` | RTSP 地址，空时由 launch 注入 `camN` |
| `stream_width` / `stream_height` | 编码尺寸 |
| `stream_bitrate` | 码率 |
| `stream_fps` | 帧率 |
| `stream_iframe_interval` / `stream_idr_interval` | 关键帧间隔 |

`stream_mode:=python` 时改用 `usv_vision` 的 `rtsp_stream_node`。

## 文档

- [快速开始](docs/GMSL_QUICKSTART.md)
- [硬件时间戳](docs/GMSL_HARDWARE_TIMESTAMP.md)
- [内参说明](docs/CAMERA_INFO.md)
- [与 usv_vision 对接](docs/INTEGRATION_WITH_USV_VISION.md)
- [Jetson 编译验证](docs/JETSON_VERIFY_CHECKLIST.md)
- [多相机同步](README_MULTI_SYNC.md)
