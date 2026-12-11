# 三相机鱼眼全景（usv_panorama）

> 更新：2026-12-11。当前版本以实时性优先，画布保持 72.4° 全上下。
> 34° 裁切版配置仍然保留，可随时切回。

## 1. 当前状态

- 室内测试机：`nvidia@192.168.0.122`
- 三路 GMSL 相机：`left / front / right`
- 全景模式：公共垂直 **72.4°**，全画布 **2784×1317**
- 拼接帧率：**30fps**
- 实时推流：H.264 **2784×1312 @30fps**，8Mbps
- 录像：当前 `record: no`，只推流不录像
- 三路 YOLO + 毫米波：保留独立链路，当前未启动
- 当前负载参考（推流开启）：
  - `panorama_node` CPU 约 148%，GPU 拼接 18–19ms
  - 三路相机 CPU 约 55% / 55% / 94%
  - `mediamtx` CPU 约 1.3%
- 不推流时 `panorama_node` GPU 拼接约 14–15ms，CPU 约 114–128%。

## 2. 分辨率链路

```text
相机原生 1920×1536@30
  → 全景输入 image_pano/compressed 1280×1024 JPEG Q95
  → panorama_node 画布 2784×1317 BGR8
  → ROS image_raw 2784×1317
  → H264 推流 2784×1312（16 对齐，裁 5 行）
```

画布参数：

```text
f_c   = 900
yaw   = -98.283° .. +78.960°
pitch = -36.38° .. +36.00°
```

| 环节 | 分辨率/格式 |
|---|---|
| 相机原生 | `1920×1536`，30fps |
| 全景输入 `image_pano` | `1280×1024` JPEG Q95，三路 |
| 全景画布/ROS 输出 | **`2784×1317` BGR8** |
| H.264 推流/录像 | **`2784×1312`**（16 对齐，裁 5 行） |
| 垂直范围 | `72.38°` |
| 水平画布 | `177.24°`；实际连续覆盖约 `175.2°` |
| 34° 基线 | `2784×552` |

`f_c=900`。全分辨率实时建议走 RTSP；ROS Image 的 `2784×1317 BGR` 是 11MB/帧，rqt 约 13–15Hz，这是 DDS/显示瓶颈，不是 CUDA 拼接掉帧。

## 3. 架构图

```mermaid
flowchart LR
  subgraph CAM["3× GMSL 1920×1536@30（物理左→中→右）"]
    L["left<br/>/dev/video2"]
    F["front<br/>/dev/video0"]
    R["right<br/>/dev/video1"]
  end

  subgraph DRV["gmsl_camera_node_cpp ×3"]
    DL["left node"]
    DF["front node"]
    DR["right node"]
  end

  L --> DL
  F --> DF
  R --> DR

  DL --> DOUT
  DF --> DOUT
  DR --> DOUT

  subgraph PUB["驱动输出"]
    DOUT["三路图像分发"]
    RAW["image_raw<br/>1920×1536 BGR<br/>仅调试订阅时发布"]
    ALGO["image_algo<br/>640×512 raw"]
    JP["image_pano/compressed<br/>1280×1024 JPEG Q95<br/>仅全景订阅时生成"]
  end

  DOUT --> RAW
  DOUT --> ALGO
  DOUT --> JP

  JP -->|"image_pano 三路"| PN["panorama_node"]
  ALGO -->|"image_algo"| YOLO["3× YOLO → mmWave<br/>当前未启动"]

  PN --> SYNC["stamp 匹配<br/>30ms 窗口"]
  SYNC --> CUDA["CUDA remap + blend<br/>f_c=900"]
  CAL["离线自标定<br/>Scaramuzza + RANSAC/Kabsch"] -.-> CUDA

  CUDA --> IMG["全景画布<br/>2784×1317 BGR8"]

  IMG --> ROS["/perception/camera/panorama/image_raw<br/>full BGR"]
  IMG --> ENC["BGR→BGRA<br/>H264Streamer"]

  ENC --> RTSP["H.264<br/>2784×1312 @30fps / 8Mbps"]
  RTSP --> MTX["mediamtx :8554/panorama<br/>record: no"]
  RTSP --> VIEW["VLC / ffplay<br/>全分辨率实时"]

  ROS --> RQT["rqt / ROS Image 订阅<br/>约 13–15Hz"]

  MTX -.->|"record: yes（未启用）"| REC["fmp4 录像文件"]
```

## 4. 关键链路说明

### 4.1 相机

- 物理顺序：`left → front → right`
- 软件映射：
  - `front = /dev/video0`
  - `left = /dev/video2`
  - `right = /dev/video1`
- 相机原生输出 `1920×1536@30`，Scaramuzza 鱼眼模型。
- `image_pano/compressed` 只在全景节点订阅时生成，避免无谓 JPEG 编码。
- `image_raw` 只在调试/录像等订阅时发布。
- `image_algo` 是 `640×512`，继续给三路 YOLO 与毫米波融合使用；当前未启动。

### 4.2 全景节点

- 订阅三路 `image_pano/compressed`；
- 用时间戳最近匹配组成 triplet，窗口 `30ms`；
- CUDA `remap + blend`，LUT 由标定 JSON 生成；
- 输出全画布 `2784×1317`；
- 同时输出状态 JSON 和 H.264 RTSP；
- 当前 `out_` 为 BGR8，推流前转 BGRA。

### 4.3 查看与录像

- **全分辨率实时**：RTSP
  - `rtsp://192.168.0.122:8554/panorama`
  - 建议 VLC/ffplay 使用 TCP。
- **rqt 查看**：订阅 `/perception/camera/panorama/image_raw`
  - 全分辨率 BGR 11MB/帧，约 13–15Hz；
  - 34° 基线是 4.6MB/帧，约 20Hz；
  - 这是 ROS/DDS/显示瓶颈，不是 CUDA 拼接掉帧。
- **录像**：当前关闭，mediamtx `record: no`。
  - 之前两次测试录像存在启动阶段丢帧，暂不作为证据；
  - 后续如恢复录像，需要先解决 H.264/RTSP 建链阶段的丢帧问题。

## 5. 配置文件

- 当前全画布：
  - `config/panorama_indoor_swapped_1280_full.yaml`
  - `config/panorama_extrinsics_indoor_swapped_1280_full.json`
- 34° 基线：
  - `config/panorama_indoor_swapped_1280.yaml`
  - `config/panorama_extrinsics_indoor_swapped_1280_34.json`
- 标定原理：MATLAB/Scaramuzza 鱼眼模型 + 3-DOF 旋转 RANSAC/Kabsch，不使用 homography。

## 6. 启停命令

```bash
# 相机
cd /home/nvidia/usv_ws_m10
source /opt/ros/humble/setup.bash
source /home/nvidia/usv_ws_nav2/install/setup.bash
source install/setup.bash
ros2 launch usv_vision jetson_gmsl_full.launch.py \
  cameras:="['front','left','right']" inference:=false stream_mode:=off

# 全景
ros2 run usv_panorama panorama_node --ros-args \
  --params-file src/usv_perception/usv_panorama/config/panorama_indoor_swapped_1280_full.yaml

# 推流（当前服务名沿用 start_record，但 mediamtx record:no）
ros2 service call /panorama_node/start_record std_srvs/srv/Trigger "{}"

# 停止推流
ros2 service call /panorama_node/stop_record std_srvs/srv/Trigger "{}"
```

mediamtx 需要单独启动：

```bash
cd /home/nvidia
setsid nohup /home/nvidia/mediamtx /home/nvidia/mediamtx.yml > /home/nvidia/mediamtx.log 2>&1 &
```

## 7. 已知限制

1. ROS 全分辨率 BGR 图像 11MB/帧，rqt 只有约 13–15Hz；全分辨率实时请用 RTSP。
2. H.264 输出为 `2784×1312`，与 ROS 的 `2784×1317` 差 5 行（16 对齐）。
3. 当前录像关闭；之前测试录像存在启动阶段丢帧，暂不作为证据。
4. 三路 YOLO、毫米波、nav 未加入这一版整体联调。
5. 节点重启后需要重新调用 `start_record` 才会起推流；后续可增加“开机自动推流”和明确的 `start_stream`/`stop_stream` 服务。
