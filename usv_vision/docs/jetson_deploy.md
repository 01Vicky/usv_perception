# usv_vision Jetson 部署

## 依赖

- Ubuntu 22.04 / JetPack；
- ROS 2 Humble；
- OpenCV、GStreamer、cv_bridge；
- TensorRT 与 PyTorch/ultralytics（YOLO 推理）；
- Miivii GMSL SDK（C++ 驱动）。

## 板端检查

```bash
bash usv_vision/scripts/board_bringup_probe.sh
bash usv_vision/scripts/preflight_check.sh
```

`preflight_check.sh` 检查：

- `/dev/video*` 与 `device_path`；
- `camera_info_url` 与标定文件；
- YOLO engine；
- 三路蒙板；
- Python 依赖。

## 编译

```bash
cd <ws>
source /opt/ros/humble/setup.bash
colcon build --packages-select usv_vision_gmsl_cpp usv_panorama usv_vision --symlink-install
source install/setup.bash
```

## 启动

采集 + 识别 + 内置 H.264：

```bash
ros2 launch usv_vision jetson_gmsl_full.launch.py \
  cameras:="['front','left','right']" \
  inference:=true \
  stream_mode:=internal \
  stream_overlay:=raw
```

只采集：

```bash
ros2 launch usv_vision jetson_gmsl_full.launch.py \
  cameras:="['front','left','right']" \
  inference:=false \
  stream_mode:=off
```

全景：

```bash
ros2 launch usv_panorama panorama.launch.py \
  params_file:=profiles/realboat_m8_20261211/panorama_boat_1280_full.yaml
```

## YOLO engine

engine 与 GPU/TensorRT 版本绑定，换板后重新导出：

```bash
python3 usv_vision/scripts/export_engine_jetson.py \
  --model model/yolo11n.pt \
  --out model/jetson/yolo11n_fp16_640.engine
```

配置 `yolo_infer.yaml` 的 `engine_path` 指向生成文件。

## RTSP

本机 mediamtx：

```bash
bash usv_vision/scripts/start_mediamtx.sh
```

检查流：

```bash
ffprobe -v error -show_entries stream=codec_name,width,height \
  -of csv rtsp://127.0.0.1:8554/cam1
```

## 健康检查

```bash
bash usv_vision/scripts/gmsl_health_check.sh
CHECK_ROS=1 bash usv_vision/scripts/gmsl_health_check.sh
```
