# GMSL 多相机硬件同步

`gmsl_multi_camera_sync_node` 在一个进程内控制多路相机，使用硬件触发同步。

## 文件

```text
src/gmsl_multi_camera_sync_node.cpp
config/gmsl_multi_sync.yaml
launch/gmsl_sync_multi.launch.py
```

## 与单相机节点

| 特性 | `gmsl_camera_node_cpp` | `gmsl_multi_camera_sync_node` |
|---|---|---|
| 进程 | 每相机一个进程 | 所有相机一个进程 |
| 同步 | 各相机独立 | 硬件触发同步 |
| 配置 | 每路一个 YAML | 一个 YAML 相机列表 |
| 场景 | 单相机、独立启动 | 三相机同步采集 |

## 当前配置

```yaml
cameras:
  devices: ["/dev/video0", "/dev/video1", "/dev/video2"]
  sensor_names: ["front", "left", "right"]
  topics:
    - /sensors/camera/front/image_raw
    - /sensors/camera/left/image_raw
    - /sensors/camera/right/image_raw
```

## 启动

```bash
cd <ws>
colcon build --packages-select usv_vision_gmsl_cpp --symlink-install
source install/setup.bash
ros2 launch usv_vision_gmsl_cpp gmsl_sync_multi.launch.py
```

## 验证

```bash
ros2 topic echo /sensors/camera/front/image_raw --field header.stamp
ros2 topic echo /sensors/camera/left/image_raw --field header.stamp
ros2 topic echo /sensors/camera/right/image_raw --field header.stamp
```

硬件同步正常时三路 stamp 差值小于 1ms。

## 扩展

编辑 `config/gmsl_multi_sync.yaml` 的 `devices`、`sensor_names`、`topics`，数组一一对应。代码支持 2–8 路。

## 故障排查

| 现象 | 处理 |
|---|---|
| 只有一路有图像 | 检查 `devices` 和相机连接 |
| 时间戳差 >10ms | 检查硬件同步配置和 GMSL 聚合器 |
| 标定缺失 | 补 `camera_info_urls` 或 `fov_*_degs`；缺标定不影响出图 |
