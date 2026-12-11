# 与 usv_vision 的对接

`usv_vision_gmsl_cpp` 负责 GMSL 采集和硬件时间戳；`usv_vision` 负责 YOLO、蒙板和 Python RTSP 回退。两者通过 ROS 话题解耦。

## 话题

```text
/sensors/camera/{sensor_name}/image_raw
/sensors/camera/{sensor_name}/camera_info
/sensors/camera/{sensor_name}/image_algo
/sensors/camera/{sensor_name}/camera_info_algo
/sensors/camera/{sensor_name}/image_pano
/sensors/camera/{sensor_name}/image_pano/compressed
/sensors/camera/{sensor_name}/camera_info_pano
/sensors/camera/{sensor_name}/frame_timing_json
/sensors/camera/{sensor_name}/driver_status
```

`usv_vision/yolo_infer_node` 默认订阅：

```text
/sensors/camera/{sensor_name}/image_algo
/sensors/camera/{sensor_name}/camera_info_algo
```

`usv_panorama` 订阅：

```text
/sensors/camera/{sensor_name}/image_pano/compressed
```

两边的 `sensor_name` 必须一致。

## 启动

采集 + 识别 + 内置 H.264：

```bash
ros2 launch usv_vision jetson_gmsl_full.launch.py \
  cameras:="['front','left','right']" \
  inference:=true \
  stream_mode:=internal
```

只启动驱动：

```bash
ros2 launch usv_vision_gmsl_cpp gmsl_multi_camera.launch.py
```

硬件同步单进程：

```bash
ros2 launch usv_vision_gmsl_cpp gmsl_sync_multi.launch.py
```

## 自检

```bash
ros2 topic list | grep /sensors/camera
ros2 topic hz /sensors/camera/front/image_algo
ros2 topic echo /sensors/camera/front/camera_info --once
ros2 topic echo /sensors/camera/front/image_pano --once
```

内参全零表示没有加载标定，节点仍会出图。

## QoS

`image_raw` 的可靠性按每路 YAML：

```text
front:    reliable / depth 2
left:     best_effort / depth 1
right:    best_effort / depth 1
```

`image_algo` 默认 `best_effort / depth 1`，`image_pano` 按 `pano_*` 参数发布。

## 时间基准

C++ 驱动使用 GMSL 硬件时间戳。与其它传感器对齐前，先运行 PTP 时间同步。详见：

- [GMSL_HARDWARE_TIMESTAMP.md](GMSL_HARDWARE_TIMESTAMP.md)
- [JETSON_VERIFY_CHECKLIST.md](JETSON_VERIFY_CHECKLIST.md)

## 替换关系

`usv_vision` 的 Python 相机节点保留用于仿真/测试；实船使用 `usv_vision_gmsl_cpp`。两者发布同名话题，下游订阅不变。
