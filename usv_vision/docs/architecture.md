# usv_vision 架构

## 包边界

| 包 | 职责 |
|---|---|
| `usv_vision_gmsl_cpp` | GMSL 采集、硬件时间戳、`image_raw` / `image_algo` / `image_pano`、内置 H.264 |
| `usv_panorama` | 三相机鱼眼 R/覆盖标定、CUDA 拼接、全景 H.264 |
| `usv_vision` | YOLO TensorRT、视图蒙板、Python RTSP 回退、整链路 launch |

## 数据流

```text
GMSL 相机 1920×1536@30
  → usv_vision_gmsl_cpp
      ├─ image_raw 1920×1536（调试/录像订阅时发布）
      ├─ image_algo 640×512（YOLO）
      ├─ image_pano/compressed 1280×1024（全景）
      └─ 内置 H.264 → mediamtx :8554/camN

image_algo
  → yolo_infer_node
  → /perception/camera/{sensor}/detections
  → /perception/camera/{sensor}/objects
  → /perception/camera/{sensor}/annotated（publish_debug_image=true）

image_pano ×3
  → panorama_node
  → /perception/camera/panorama/image_raw
  → 全景 H.264 → mediamtx :8554/panorama
```

## 识别层

`yolo_infer_node` 读取 `config/yolo_infer.yaml`：

- `engine_path` 存在时加载 TensorRT；
- engine 缺失时输出 placeholder 状态；
- 默认订阅 `image_algo`；
- 使用 `camera_info_algo` 计算方位；
- 视图蒙板默认启用，按 `{sensor}` 取本路 mask；
- 检测结果发布 `detections` / `objects`，可选 `annotated`。

## 转发层

`stream_mode:=internal` 时使用采集节点内置 H.264，不启动 Python 推流节点。

`stream_mode:=python` 时启动 `rtsp_stream_node`，订阅 `image_raw` 并推 RTSP。该路径作为回退。

## 启动

```bash
ros2 launch usv_vision jetson_gmsl_full.launch.py \
  cameras:="['front','left','right']" \
  inference:=false \
  stream_mode:=internal \
  stream_overlay:=raw
```

## 边界

`usv_vision` 不负责：

- GMSL SDK 采集；
- 全景拼接；
- MQTT / MAVLink；
- 雷达、AIS、航迹融合。
