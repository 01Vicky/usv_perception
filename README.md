# usv_perception（视觉链路 / 实船 M10）

三相机视觉链路：

```text
GMSL 相机
  → usv_vision_gmsl_cpp（采集/按需分发）
  → usv_panorama（三相机鱼眼全景）
  → H.264 / RTSP
```

## 视觉功能包

| 包 | 职责 |
|---|---|
| `usv_vision_gmsl_cpp` | C++ GMSL 采集：`image_raw` 全分辨率、`image_algo` 640、`image_pano` 1280 JPEG、内置 H.264 |
| `usv_panorama` | 三相机鱼眼全景：CUDA remap/blend、ROS Image、H.264 推流 |
| `usv_vision` | YOLO TensorRT 推理、旧 Python 推流回退、launch 和配置 |

## 全景链路

```text
三路相机原生 1920×1536@30
  → image_pano/compressed 1280×1024 JPEG Q95
  → panorama_node（CUDA）
  → ROS: 3019×1317（实船 190.2° 覆盖）
  → H264: 3008×1312 @30fps, 8Mbps
  → rtsp://127.0.0.1:8554/panorama
```

配置按机器放在全景包：

```text
usv_panorama/profiles/realboat_m8_20261211/
usv_panorama/profiles/realboat_baseline/
usv_panorama/profiles/indoor_1280_full/
usv_panorama/profiles/indoor_1280_34/
```

当前实船使用 **m8** 接缝参数：

```yaml
feather_deg: 8.0
seam_right_bias_deg: -8.0
sync_slop_ms: 30.0
max_age_ms: 200.0
latest_fallback: false
```

原版参数保留在：

```text
usv_panorama/profiles/realboat_baseline/
```

## 构建

```bash
colcon build --packages-select \
  usv_vision_gmsl_cpp usv_panorama usv_vision \
  --cmake-args \
  -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc \
  -DCMAKE_CUDA_ARCHITECTURES=87
```

## 启动

相机原始命令保持不变：

```bash
ros2 launch usv_vision jetson_gmsl_full.launch.py \
  cameras:="['front','left','right']" \
  inference:=false \
  stream_mode:=internal \
  stream_overlay:=raw
```

全景节点单独启动：

```bash
ros2 run usv_panorama panorama_node --ros-args \
  --params-file usv_panorama/profiles/realboat_m8_20261211/panorama_boat_1280_full.yaml
```

launch 按 profile 启动，自动解析 YAML 和 extrinsics 的绝对路径：

```bash
ros2 launch usv_panorama panorama.launch.py \
  profile:=realboat_m8_20261211
```

推流：

```bash
ros2 service call /panorama_node/start_record std_srvs/srv/Trigger "{}"
ros2 service call /panorama_node/stop_record std_srvs/srv/Trigger "{}"
```

`start_record` 仅启动 pano 的 H.264 推流；mediamtx `record` 由外部配置控制。全分辨率 ROS 图默认按订阅发布：无订阅者时不构造、不拷贝、不发布 3019×1317 BGR，H.264 不受影响。

## 自标定（R / 覆盖）

自标定只估计三路相机相对旋转 R 和覆盖范围，不优化内参。原生内参唯一来源是驱动包：

```text
usv_vision_gmsl_cpp/config/gmsl_camera_cpp_{front,left,right}.yaml
  → camera_info_url
  → usv_vision_gmsl_cpp/config/calib/*.json
```

相机已启动并 source 环境后，一键运行：

```bash
./usv_panorama/tools/selfcal/run_selfcal.sh /path/to/new/output
```

脚本默认抓三路 `image_pano/compressed` 1280、运行自标定并生成 pano 用的 1280 内参；相机没启动时直接报错，不会自动启动相机，也不会覆盖 `usv_panorama/profiles/`。需要 1920 精度时使用 `SELF_CAL_SOURCE=raw`，并先停止 pano。

输出是草稿，人工确认后再把 `panorama_extrinsics_*.json` 和 `calib_1280/` 一起拷进 profile。详细输入/输出和离线回归用法见：

```text
usv_panorama/tools/selfcal/README.md
```

亮度/重叠统计：

```bash
python3 usv_panorama/tools/selfcal/brightness_stats.py \
  --triplets <triplets> \
  --profile realboat_m8_20261211 \
  --out <brightness_report>
```

## 目录

```text
usv_panorama/
  config/                         # 默认示例
  profiles/                       # 机器配置
    realboat_m8_20261211/
    realboat_baseline/
    indoor_1280_full/
    indoor_1280_34/
  docs/
    realboat_m8_20261211.md
    recording.md
  tools/selfcal/
usv_vision_gmsl_cpp/
usv_vision/
README_M10.md
```

## 已知限制

- 实船相机 header stamp 曾出现跳变；时间同步后重启相机和 pano 可恢复。
- `latest_fallback` 默认关闭；开启后会在时间戳配对失败时用三路最新帧，代价是近场重影和相机掉线时旧帧冻结。
- 全垂直画面下 front-right 近场仍有轻微重影，m8 是当前较合适的接缝参数，但不是彻底消除。
- 当前 `usv_panorama` 的 H.264 输出是 16 对齐的 3008×1312，ROS 输出仍是 3019×1317。
