# GMSL 硬件时间戳快速开始

## 编译

```bash
cd <ws>
colcon build --packages-select usv_vision_gmsl_cpp
source install/setup.bash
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

指定配置：

```bash
ros2 launch usv_vision_gmsl_cpp gmsl_camera_cpp.launch.py \
  config:=$(ros2 pkg prefix usv_vision_gmsl_cpp)/share/usv_vision_gmsl_cpp/config/gmsl_camera_cpp_left.yaml
```

## 验证时间戳

```bash
ros2 node list
ros2 topic echo /sensors/camera/front/frame_timing_json
```

`source_type`：

```text
v4l2_gmsl_hw_timestamp   硬件时间戳
v4l2_gmsl                系统时间
```

三路时间戳：

```bash
ros2 topic echo /sensors/camera/front/image_raw --field header.stamp
ros2 topic echo /sensors/camera/left/image_raw --field header.stamp
ros2 topic echo /sensors/camera/right/image_raw --field header.stamp
```

硬件同步时三路 stamp 差值小于 1ms。

## 配置

```text
config/gmsl_camera_cpp_front.yaml
config/gmsl_camera_cpp_left.yaml
config/gmsl_camera_cpp_right.yaml
config/gmsl_camera_template.yaml
```

换设备或改分辨率时编辑 YAML 的 `device_path`、`width`、`height`、`fps`；launch 不提供 `device_path:=` 覆盖。

## 故障排查

| 现象 | 处理 |
|---|---|
| `gmsl_camera_node_cpp` 不存在 | 检查 `/opt/miivii/` 和 CMake 编译日志 |
| 时间戳全 0 | 等相机初始化 2–3 秒 |
| `source_type=v4l2_gmsl` | YAML 设置 `enable_hardware_timestamp: true` |
| SDK 初始化失败 | 检查 `/dev/video*` 权限和库路径 |
| 三路时间戳差 >10ms | 检查 GMSL 聚合器和硬件同步配置 |

## 下一步

- [硬件时间戳详细文档](GMSL_HARDWARE_TIMESTAMP.md)
- [内参说明](CAMERA_INFO.md)
- 配置模板：`config/gmsl_camera_template.yaml`
