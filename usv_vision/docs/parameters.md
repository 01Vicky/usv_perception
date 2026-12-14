# 参数参考手册（视觉链路）

当前实船配置为 `front/left/right` 三路。参数文件在 `usv_vision_gmsl_cpp/config/` 和 `usv_vision/config/`。

## 1. `gmsl_camera_cpp_*.yaml`

| 参数 | 当前值 | 说明 |
|---|---|---|
| `sensor_name` | `front` / `left` / `right` | 决定话题 `/sensors/camera/<name>/...` |
| `device_path` | `/dev/video2` / `/dev/video1` / `/dev/video3` | 换板/换相机时核对 |
| `width` / `height` | `1920` / `1536` | 原生分辨率 |
| `fps` | `30.0` | 原生帧率 |
| `camera_info_url` | `config/calib/*.json` | 原生内参；相对驱动包 share 解析 |
| `enable_hardware_timestamp` | `true` | SDK 硬件时间戳 |
| `publish_only_when_subscribed` | `true` | 无订阅者时不发 `image_raw` / `image_algo` / `camera_info` |
| `image_qos_reliability` | front `reliable`，left/right `best_effort` | `image_raw` 发布可靠性 |
| `image_qos_depth` | front `2`，left/right `1` | `image_raw` 队列深度 |
| `enable_algo_stream` | `true` | 发布 `image_algo` |
| `algo_width` / `algo_height` | `640` / `512` | 算法图尺寸 |
| `algo_resize_backend` | `cpu` | `cpu` 或 `cuda` |
| `algo_transport` | `raw` | `raw` / `jpeg`；当前使用 raw |
| `enable_internal_stream` | `false` | 由 launch 的 `stream_mode` 下发 |
| `stream_rtsp_url` | `""` | 空时由 launch 注入 `rtsp://127.0.0.1:8554/camN` |
| `stream_width` / `stream_height` | `960` / `768` | 内置 H.264 输出尺寸 |
| `stream_bitrate` | `2000000` | 内置 H.264 码率 |
| `stream_fps` | `30` | 内置 H.264 帧率 |
| `enable_pano_stream` | `true` | 发布 `image_pano` |
| `pano_width` / `pano_height` | `1280` / `1024` | 全景输入尺寸 |
| `pano_transport` | `jpeg` | `jpeg` / `raw` |
| `pano_jpeg_quality` | `95` | JPEG 质量 |

`image_pano` 话题：

```text
/sensors/camera/{front,left,right}/image_pano
/sensors/camera/{front,left,right}/image_pano/compressed
/sensors/camera/{front,left,right}/camera_info_pano
```

## 2. `usv_vision/config/yolo_infer.yaml`

| 参数 | 当前值 | 说明 |
|---|---|---|
| `engine_path` | `model/jetson/yolo11n_fp16_640.engine` | TensorRT engine；相对启动目录 |
| `model_backend` | `tensorrt` | 推理后端 |
| `use_algo_image` | `true` | 订阅 `image_algo` |
| `reference_width` / `reference_height` | `1920` / `1536` | bbox 坐标基准 |
| `infer_width` / `infer_height` | `640` / `640` | engine 输入尺寸 |
| `enable_mask` | `true` | 当前实船启用视图蒙板 |
| `mask_path` | `config/masks/{sensor}_mask.png` | 按路取蒙板 |
| `conf_threshold` / `iou_threshold` | `0.40` / `0.55` | 检测阈值 |
| `max_det` | `20` | 每帧最大检测数 |
| `class_name_allowlist` | `["boat"]` | 类别过滤 |
| `publish_debug_image` | `false` | `annotated` 调试图 |
| `publish_legacy_targets` | `true` | 发布 `objects` |

## 3. `usv_vision/config/rtsp_stream.yaml`

仅 `stream_mode:=python` 时生效。

| 参数 | 当前值 | 说明 |
|---|---|---|
| `input_image_topic` | `""` | 空时按 `sensor_name` 推导 `image_raw` |
| `rtsp_url` | `rtsp://127.0.0.1:8554/cam1` | launch 会覆盖为 cam1/cam2/cam3 |
| `width` / `height` | `1920` / `1536` | 必须与输入一致 |
| `fps` / `bitrate` | `30` / `4000000` | 编码参数 |
| `reconnect_delay_sec` | `3.0` | 断线重连间隔 |

## 4. `usv_vision/launch/jetson_gmsl_full.launch.py`

| 参数 | 默认 | 说明 |
|---|---|---|
| `cameras` | `['front', 'rear']` | 实船显式传 `['front','left','right']` |
| `inference` | `true` | 是否每路启动 YOLO |
| `stream_mode` | `internal` | `internal` / `python` / `off` |
| `streaming` | `""` | 兼容旧参数：`true`→python，`false`→off |
| `algo_stream` | `true` | 是否发布 `image_algo` |
| `algo_transport` | `raw` | `raw` / `jpeg` |
| `stream_overlay` | `raw` | `raw` / `boxes` |

实船命令：

```bash
ros2 launch usv_vision jetson_gmsl_full.launch.py \
  cameras:="['front','left','right']" \
  inference:=false \
  stream_mode:=internal \
  stream_overlay:=raw
```

## 5. 当前全景参数

全景节点参数在 `usv_panorama/config/panorama.yaml` 和 `usv_panorama/profiles/*/panorama_*.yaml`：

```text
front_topic / left_topic / right_topic: /sensors/camera/{cam}/image_pano/compressed
input_compressed: true
publish_only_when_subscribed: true
sync_slop_ms: 30.0
max_age_ms: 200.0
latest_fallback: false
seam_right_bias_deg: -8.0
record_rtsp_url: rtsp://127.0.0.1:8554/panorama
record_out_height: 1312
record_fps: 30
```

当前 `record` 关闭，只推流。
