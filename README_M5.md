# usv_perception（五米船视觉） 2026-11-24

本仓库分支 `feature/M5` 是五米船实船视觉代码快照，来源于 2026-11-24 板子工作区备份
（`usv_ws_test/src/usv_perception/`），基础 commit `a983f7d`。

包含两个包：

- `usv_vision/`：识别、推流、掩膜、类别名解析、engine 导出与蒙板工具（Python）
- `usv_vision_gmsl_cpp/`：GMSL 三路采集 + 内置 H.264 推流（C++）

## 本船配置

| 项 | 值 |
|---|---|
| 相机设备（front） | `/dev/video0`（五米船回归映射，2026-11-22） |
| 标定 | `config/calib/10_140100061849.json`（共 13 个标定文件） |
| 相机原生 | 1920×1536 @ 30 fps |
| 推流 | `stream_bitrate: 4000000`、`stream_preset_level: 1`、**无 stream_width/height**（固定原图分辨率） |
| 识别 | `publish_debug_image=false`、`class_name_allowlist=["boat"]` |
| 蒙板 | 按路 `config/masks/{sensor}_mask.png`，三张 1920×1536 |

## 蒙板

| 文件 | 尺寸 | 字节 | 忽略区 |
|---|---|---|---|
| `front_mask.png` | 1920×1536 | 6,798 | 约 27.4% |
| `left_mask.png` | 1920×1536 | 9,222 | 约 26.6% |
| `right_mask.png` | 1920×1536 | 9,702 | 约 26.8% |
| `front.png` | 1600×1280 | 5,921 | 画蒙板底图模板 |

注意：五米船蒙板忽略区约 27%，与 10 米船（9–14%）差异很大，不可混用。

## 构建与运行

```bash
colcon build --packages-select usv_vision_gmsl_cpp usv_vision --symlink-install
```

```bash
ros2 launch usv_vision jetson_gmsl_full.launch.py cameras:="['front','left','right']" inference:=true stream_mode:=internal stream_overlay:=boxes
```

Python 入口需要带 `ultralytics` 的解释器（板上为 `/home/nvidia/venvs/usv_trt/bin/python3`），
编译后需把 `install/usv_vision/lib/usv_vision/{yolo_infer_node,rtsp_stream_node}` 的 shebang 指到它。

## 与 10 米船分支 feature/M10 的区别

| 项 | feature/M5（本分支） | feature/M10 |
|---|---|---|
| 设备映射 | `/dev/video0` | `/dev/video2` |
| 标定 | 13 个，含 `10_140100061849.json` | 10 个，含 `42_140100141849.json` |
| 推流分辨率 | 固定 1920×1536 | 960×768（`stream_width/height`） |
| 码率/preset | 4 Mbps / 1 | 2 Mbps / 2 |
| 蒙板忽略区 | 约 27% | 约 9–14% |
| C++ 降分辨率参数 | 无 | 有（`out_width/out_height`） |

## 不包含

- TensorRT engine（需在目标板重导）
- 采集数据、bag、日志
