# GMSL 采集实现总结

## 文件结构

```text
usv_vision_gmsl_cpp/
├── include/usv_vision_gmsl_cpp/
│   ├── camera_info_loader.hpp
│   ├── camera_image_publishers.hpp
│   ├── h264_streamer.hpp
│   └── gmsl_camera.hpp
├── src/
│   ├── gmsl_camera_node_cpp.cpp
│   ├── gmsl_multi_camera_sync_node.cpp
│   └── h264_streamer.cpp
├── config/
│   ├── gmsl_camera_cpp_front.yaml
│   ├── gmsl_camera_cpp_left.yaml
│   ├── gmsl_camera_cpp_right.yaml
│   ├── gmsl_camera_template.yaml
│   ├── gmsl_multi_sync.yaml
│   └── calib/
├── launch/
│   ├── gmsl_camera_cpp.launch.py
│   ├── dual_gmsl_cpp.launch.py
│   ├── gmsl_multi_camera.launch.py
│   └── gmsl_sync_multi.launch.py
└── docs/
```

## 实现内容

### 硬件时间戳

C++ 节点直接调用 Miivii GMSL SDK，图像和硬件时间戳在同一采集路径获取。`enable_hardware_timestamp` 控制启用；失败时回退 `v4l2_gmsl` 时间源。

### 多相机同步

- `gmsl_multi_camera.launch.py`：每相机一个进程，独立启动；
- `gmsl_sync_multi.launch.py`：单进程控制多相机，硬件触发同步；
- `config/gmsl_multi_sync.yaml`：当前配置 front/left/right 三路。

### 内参加载

`camera_info_loader.hpp` 从 `camera_info_url` 读取 Scaramuzza/针孔标定，按目标分辨率自动缩放并缓存。

### 图像分发

`camera_image_publishers.hpp` 在采集进程内分发：

```text
image_raw + camera_info              全分辨率
image_algo + camera_info_algo        640×512
image_pano + camera_info_pano        1280×1024
```

`image_algo` 和 `image_pano` 在无订阅者时不发布。

### 内置 H.264

`h264_streamer.hpp` 在采集进程内直接编码：

```text
BGR/BGRA → nvvidconv → nvv4l2h264enc → h264parse → rtspclientsink
```

参数：

```text
enable_internal_stream
stream_rtsp_url
stream_width / stream_height
stream_bitrate
stream_fps
stream_iframe_interval / stream_idr_interval
```

`usv_vision/jetson_gmsl_full.launch.py` 的 `stream_mode:=internal` 下发这些参数。

## 话题

```text
/sensors/camera/{sensor}/image_raw
/sensors/camera/{sensor}/camera_info
/sensors/camera/{sensor}/image_algo
/sensors/camera/{sensor}/camera_info_algo
/sensors/camera/{sensor}/image_pano
/sensors/camera/{sensor}/image_pano/compressed
/sensors/camera/{sensor}/camera_info_pano
/sensors/camera/{sensor}/frame_timing_json
/sensors/camera/{sensor}/driver_status
```

## 构建

```bash
cd <ws>
colcon build --packages-select usv_vision_gmsl_cpp --symlink-install
source install/setup.bash
```

## 验证

```bash
ros2 topic echo /sensors/camera/front/frame_timing_json
ros2 topic echo /sensors/camera/front/image_pano --once
ros2 topic hz /sensors/camera/front/image_algo
```

## 约束

- Miivii SDK 不存在时 C++ 节点不编译；
- 相机序列号、`device_path`、`camera_info_url` 换板/换相机时必须核对；
- engine 不在本包，YOLO engine 由 `usv_vision` 管理。
