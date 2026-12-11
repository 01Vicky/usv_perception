# usv_perception（10 米船视觉） 2026-12-02 历史快照

> 本页是 2026-12-02 的两包快照，不包含 `usv_panorama`、profiles 和自标定。当前入口见 [README.md](README.md)。

本页记录的是当时板子工作区
`/media/nvidia/nvme0n1pnvme0n1p1/usv_ws_test/src/usv_perception/` 下的两个包：

- `usv_vision/`：识别、推流、掩膜、类别名解析、engine 导出与蒙板工具（Python）
- `usv_vision_gmsl_cpp/`：GMSL 三路采集 + 内置 H.264 推流（C++）

基础版本：commit `51f71bf`（分支 `arm`），工作区带当天改动。

## 与上游 01Vicky/usv_perception 的差异

详见随包对比文档；要点：

| 类别 | 差异 |
|---|---|
| 蒙板 | 本船三张 `sim_*`→`front/left/right_mask.png`（1920×1536），忽略区 14.0% / 9.3% / 9.4%；旧五米船蒙板在 `config/masks/bak_5m/` |
| 标定 | 本船 10 个 `config/calib/*.json` |
| 相机设备 | front `/dev/video2`、left/right 对应各自设备，`camera_info_url` 指向本船标定 |
| 推流 | 新增 `stream_width/height`（当前 **960×768**）、`bitrate 2 Mbps`、`preset 2`；框在采集节点画，nvvidconv 之后缩放到目标尺寸 |
| 识别 | `publish_debug_image=false`；`class_name_allowlist=["boat"]`；按路蒙板 `mask_path: config/masks/{sensor}_mask.png` |

## 本船配置（换船必须改）

- `config/masks/*.png`：每船不同
- `config/calib/*.json`：每船（甚至每次装相机）不同
- `device_path` / `camera_info_url`：与相机序号绑定
- `stream_width/height`、`bitrate`：按带宽与观感取舍

## 构建

```bash
colcon build --packages-select usv_vision_gmsl_cpp usv_vision --symlink-install
```

Python 入口需要用带 `ultralytics` 的解释器；本板用
`/home/nvidia/venvs/usv_trt/bin/python3`，编译后需把
`install/usv_vision/lib/usv_vision/{yolo_infer_node,rtsp_stream_node}` 的 shebang 改到该解释器
（板上的 `cb` 别名已包含这一步）。

## 运行（启动命令）

```bash
ros2 launch usv_vision jetson_gmsl_full.launch.py cameras:="['front','left','right']" inference:=true stream_mode:=internal stream_overlay:=boxes
```

## 不包含

- TensorRT engine（`model/jetson/*.engine`，跨机不可用，需在目标板重导）
- 采集数据、bag、日志
