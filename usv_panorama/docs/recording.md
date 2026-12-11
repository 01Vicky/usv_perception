# 三相机全景 RTSP 录像

当前室内配置：公共垂直 72.4°（`pitch -36.38 .. +36.00`，`f_c=900`），全景输出 **2784×1317 @30fps**。

## 数据流

```text
panorama_node (BGR8 2784x1317)
  → BGR→BGRA
  → H264Streamer / NVENC
  → rtsp://127.0.0.1:8554/panorama
  → mediamtx (fmp4 录像)
  → /home/nvidia/recordings/panorama/*.mp4
```

H.264/NVENC 要求 16 对齐，录像编码输出为 **2784×1312**（从 1317 裁 5 行），码率 8Mbps。

## mediamtx

`/home/nvidia/mediamtx.yml` 的 `paths:` 下增加：

```yaml
paths:
  panorama:
    source: publisher
    record: yes
    recordPath: "/home/nvidia/recordings/%path/%Y-%m-%d_%H-%M-%S-%f"
    recordFormat: fmp4
    recordSegmentDuration: 1h
    recordDeleteAfter: 24h
```

启动：

```bash
cd /home/nvidia
setsid nohup /home/nvidia/mediamtx /home/nvidia/mediamtx.yml > /home/nvidia/mediamtx.log 2>&1 &
```

确认端口：`ss -lnt | grep 8554`。

## 手动开始/停止

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/usv_ws_nav2/install/setup.bash
source /home/nvidia/usv_ws_m10/install/setup.bash

# 开始
ros2 service call /panorama_node/start_record std_srvs/srv/Trigger "{}"

# 停止（mediamtx 会把当前 fmp4 段落收尾）
ros2 service call /panorama_node/stop_record std_srvs/srv/Trigger "{}"
```

文件在 `/home/nvidia/recordings/panorama/`。

## 参数

在 `panorama_indoor_swapped_1280_full.yaml` 中：

- `record_rtsp_url`：`rtsp://127.0.0.1:8554/panorama`
- `record_out_height`：`1312`（0 = 自动按 16 对齐向下取整）
- `record_bitrate`：`8000000`
- `record_fps`：`30`
- `record_iframe_interval` / `record_idr_interval`：`30`
- `record_queue_depth`：`3`（队列满丢旧帧，不阻塞拼接）
- `record_warmup_ms`：`0`

## 实测

- 全景拼接：30fps，GPU 14–15ms（未录像）。
- 录像：30fps，GPU 17–18ms；`panorama_node` CPU 119–136%（未录像 114–128%）。
- 10s 录像约 9.8–10.3MB，7.2Mbps；H.264 2784×1312，ffmpeg 可正常解码/抽帧。
- 已知：每次开始录像文件开头有约 0.8–1.0s 编码器/RTSP 建链空洞；后续可改为“推流常驻 + 只切 mediamtx 录制”消除。
