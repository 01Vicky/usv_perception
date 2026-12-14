# usv_panorama

三相机鱼眼全景节点。输入三路 `image_pano/compressed`，输出 ROS 全景图和 H.264/RTSP 推流。

当前实船记录见 [docs/realboat_m8_20261211.md](docs/realboat_m8_20261211.md)。

## 当前实船配置

```text
输入：image_pano/compressed 1280×1024 JPEG Q95 ×3
ROS： 3019×1317 BGR8
H264：3008×1312 @30fps，8Mbps
RTSP：rtsp://127.0.0.1:8554/panorama
接缝：seam_right_bias_deg = -8.0（m8）
```

同步参数：

```text
sync_slop_ms   = 30.0
max_age_ms     = 200.0
latest_fallback = false
```

`latest_fallback=true` 时，配对失败会使用三路最新帧，保持输出帧率；近场重影和旧帧风险同时存在。正常运行保持 `false`。

## 数据流

```text
三路相机 1920×1536@30
  → 驱动 image_pano/compressed 1280×1024 JPEG Q95
  → panorama_node
      → 按 header stamp 配对
      → CUDA remap + blend
      → ROS /perception/camera/panorama/image_raw
      → H264Streamer
  → mediamtx :8554/panorama
```

`image_pano` 只在有订阅者时生成。`image_algo` 继续供 YOLO/毫米波链路使用，不经过全景节点。

## 配置

默认示例：

```text
usv_panorama/config/panorama.yaml
usv_panorama/config/panorama_extrinsics.json
```

机器配置：

```text
usv_panorama/profiles/realboat_m8_20261211/
usv_panorama/profiles/realboat_baseline/
usv_panorama/profiles/indoor_1280_full/
usv_panorama/profiles/indoor_1280_34/
```

启动：

```bash
ros2 launch usv_panorama panorama.launch.py \
  profile:=realboat_m8_20261211
```

室内：

```bash
ros2 launch usv_panorama panorama.launch.py \
  profile:=indoor_1280_full
```

`params_file` 仍可用于指定任意 YAML；使用 `profile` 时 launch 会自动把 `calib_json` 解析成绝对路径。

## H.264 / RTSP

服务：

```bash
ros2 service call /panorama_node/start_record std_srvs/srv/Trigger "{}"
ros2 service call /panorama_node/stop_record std_srvs/srv/Trigger "{}"
```

`start_record` 启动 pano 的 H.264 推流。mediamtx 服务端 `record` 独立配置，当前实船关闭，只推流不落盘。

全分辨率 ROS 图默认按订阅发布：

```yaml
publish_only_when_subscribed: true
```

没有订阅 `/perception/camera/panorama/image_raw` 时，不构造、不拷贝、不发布 3019×1317 BGR；rqt 或其他订阅者连接后下一帧恢复。H.264 推流不受影响。

H.264 宽高按 16 对齐向下取整：

```text
3019 → 3008
2784 → 2784
```

ROS 输出保持原始画布，H.264 只裁掉对齐产生的行/列。

## 自标定

R/覆盖自标定工具：

```bash
./usv_panorama/tools/selfcal/run_selfcal.sh /path/to/new/output
```

默认抓 `image_pano/compressed` 1280，不打断 pano；`SELF_CAL_SOURCE=raw` 切到 1920 raw，运行前停 pano。工具从 `usv_vision_gmsl_cpp/config/calib/` 读取原生内参，按抓图分辨率自适应，并生成 pano 用的 1280 内参。输出不自动覆盖 `usv_panorama/profiles/`。

亮度/重叠统计：

```bash
python3 usv_panorama/tools/selfcal/brightness_stats.py \
  --triplets <triplets> \
  --profile realboat_m8_20261211 \
  --out <brightness_report>
```

详细输入输出见 [tools/selfcal/README.md](tools/selfcal/README.md)。

资源测试和待优化项见 [docs/resource_optimization_20261214.md](docs/resource_optimization_20261214.md)。

## 构建

```bash
colcon build --packages-select usv_panorama \
  --cmake-args \
  -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc \
  -DCMAKE_CUDA_ARCHITECTURES=87
```

## 已知限制

- 右侧近场在全垂直画面下仍有轻微重影，m8 是当前版本，feather/bias 不能完全消除。
- ROS 全分辨率 BGR 图像约 11MB/帧，rqt 订阅约 13–15Hz；全分辨率实时用 RTSP。
- pano 运行时固定使用 1280 内参，不做动态内参缩放；换输入分辨率时重新生成对应 profile。
- 录像未启用；当前只推流。
