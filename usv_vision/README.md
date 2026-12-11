# usv_vision

`usv_perception` 的 Python 视觉包，负责：

- YOLO TensorRT 推理；
- 视图蒙板；
- Python RTSP 推流回退；
- `jetson_gmsl_full.launch.py` 的整链路启动；
- engine 导出、蒙板生成、链路检查脚本。

相机采集在 `usv_vision_gmsl_cpp`（C++）；三相机全景在 `usv_panorama`。

## 当前启动入口

实船当前相机、识别、推流：

```bash
ros2 launch usv_vision jetson_gmsl_full.launch.py \
  cameras:="['front','left','right']" \
  inference:=false \
  stream_mode:=internal \
  stream_overlay:=raw
```

参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `cameras` | `['front', 'rear']` | 相机列表；实船用 `['front','left','right']` |
| `inference` | `true` | 是否启动每路 YOLO 节点 |
| `stream_mode` | `internal` | `internal`=C++ 驱动内置 H.264；`python`=Python RTSP 回退；`off`=不推流 |
| `stream_overlay` | `raw` | `raw`=原图；`boxes`=原图 + 目标框 |
| `algo_stream` | `true` | 是否发布 `image_algo` |
| `algo_transport` | `raw` | `raw` / `jpeg`；`jpeg` 已实现，当前不采用 |
| `streaming` | 空 | 兼容旧参数：`true`→`python`，`false`→`off` |

`cameras` 的 launch 默认值是历史通用值；实船命令显式传 `front/left/right`。

## 图像链路

```text
usv_vision_gmsl_cpp
  → image_raw 1920×1536（调试/录像订阅时发布）
  → image_algo 640×512（YOLO 默认输入）
  → image_pano/compressed 1280×1024（usv_panorama 订阅）
  → 内置 H.264 → mediamtx :8554/camN
```

YOLO 默认订阅 `image_algo`。驱动关闭 `enable_algo_stream` 时，把 `use_algo_image` 设为 `false`，识别回退订阅 `image_raw`。

## YOLO

配置：

```text
usv_vision/config/yolo_infer.yaml
```

关键参数：

```text
engine_path: model/jetson/yolo11n_fp16_640.engine
model_backend: tensorrt
use_algo_image: true
infer_width / infer_height: 640 / 640
enable_mask: true
mask_path: config/masks/{sensor}_mask.png
class_name_allowlist: ["boat"]
publish_debug_image: false
```

engine 存在时加载 TensorRT；engine 缺失时节点进入 placeholder 状态并输出状态，不执行推理。engine 与 Jetson/TensorRT 版本绑定，换板后重新导出。

输出话题：

```text
/perception/camera/{sensor}/detections
/perception/camera/{sensor}/objects
/perception/camera/{sensor}/annotated       # publish_debug_image=true 时
```

## 蒙板

三路蒙板：

```text
usv_vision/config/masks/front_mask.png
usv_vision/config/masks/left_mask.png
usv_vision/config/masks/right_mask.png
```

生成与检查工具：

```bash
python3 usv_vision/scripts/make_mask.py --help
python3 usv_vision/scripts/draw_mask.py --help
```

修改蒙板后重新编译安装，或更新安装目录下的 `share/usv_vision/config/masks/`，再调用：

```bash
ros2 service call /perception/camera/front/reload_mask std_srvs/srv/Trigger "{}"
```

## Python RTSP 回退

`stream_mode:=python` 时启动 `rtsp_stream_node`，配置：

```text
usv_vision/config/rtsp_stream.yaml
```

输入默认是 `/sensors/camera/{sensor}/image_raw`。实船正常路径使用 `stream_mode:=internal`。

## 脚本

| 脚本 | 作用 |
|---|---|
| `scripts/preflight_check.sh` | 板端配置/设备/标定/engine 检查 |
| `scripts/board_bringup_probe.sh` | 板端环境探测 |
| `scripts/export_engine_jetson.py` | 导出 TensorRT engine 和 names sidecar |
| `scripts/make_mask.py` / `make_masks.py` / `draw_mask.py` | 蒙板生成与检查 |
| `scripts/gmsl_health_check.sh` | GMSL 设备与出图检查 |
| `scripts/start_mediamtx.sh` | 启动本机 mediamtx |
| `scripts/gmsl_to_rtsp.sh` / `gmsl_to_rtmp.sh` | 独立 GStreamer 推流 |
| `scripts/record_variant.sh` / `jetson_collect_benchmarks.sh` | 性能采样 |

## 文档

当前：

- [参数参考](docs/parameters.md)
- [图像链路架构](docs/architecture.md)
- [蒙板使用](docs/mask_usage.md)
- [运行命令手册](docs/命令手册.md)
- [Jetson 部署](docs/jetson_deploy.md)

历史：

- [早期 bring-up 记录](docs/archive/legacy_bringup.md)
- [性能报告与归档](docs/archive/README.md)

## 当前限制

- `vision_test/` 测试脚本不在当前分支；历史流程见 [docs/archive/vision_test_plan.md](docs/archive/vision_test_plan.md)。
- `publish_debug_image=true` 会增加编码和带宽开销；性能测试保持 `false`。
- `algo_transport=jpeg` 已实现，三路解码开销高，当前默认 `raw`。
