# 录像 / RTSP 推流配置

`panorama_node` 的 `start_record` 服务启动 H.264 推流。mediamtx 服务端是否落盘由 mediamtx 配置决定。

当前实船：

```text
pano H264: 3008×1312 @30fps, 8Mbps
mediamtx:  8554/panorama
record:    no
```

## mediamtx 落盘

需要录像时，在 mediamtx 配置中为 `panorama` 路径开启 record：

```yaml
paths:
  panorama:
    record: yes
    recordPath: "/home/nvidia/recordings/%path/%Y-%m-%d_%H-%M-%S-%f"
    recordFormat: fmp4
    recordSegmentDuration: 1h
    recordDeleteAfter: 24h
```

确认端口：

```bash
ss -lnt | grep 8554
```

## pano 推流

```bash
ros2 service call /panorama_node/start_record std_srvs/srv/Trigger "{}"
ros2 service call /panorama_node/stop_record std_srvs/srv/Trigger "{}"
```

文件在：

```text
/home/nvidia/recordings/panorama/
```

## pano 参数

在 profile YAML 中配置：

```text
record_rtsp_url: rtsp://127.0.0.1:8554/panorama
record_out_width: 0
record_out_height: 1312
record_bitrate: 8000000
record_fps: 30
record_iframe_interval: 30
record_idr_interval: 30
record_queue_depth: 3
record_warmup_ms: 0
```

`record_out_height: 1312` 对应实船 3019×1317 画布的 16 对齐高度；宽度按 `record_out_width: 0` 自动对齐到 3008。

## 实测

室内 2784×1317 输入、H.264 2784×1312：

```text
录像：30fps
GPU 拼接：17–18ms
panorama_node CPU：119–136%
未录像：114–128%
```

RTSP 建链开始阶段存在约 0.8–1.0s 空洞。当前实船不启用录像，只推流。
