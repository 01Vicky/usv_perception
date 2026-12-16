# 全景自标定（R / 覆盖）

工具估计三路鱼眼相机的相对旋转 `R`，并输出水平覆盖和 overlap。它只做 R/覆盖，不优化相机内参。

原生内参唯一来源：

```text
usv_vision_gmsl_cpp/config/gmsl_camera_cpp_{front,left,right}.yaml
  → camera_info_url
  → usv_vision_gmsl_cpp/config/calib/*.json
```

工具不修改驱动标定，不启动相机，不改 mediamtx，不覆盖 `usv_panorama/profiles/`。

## 一键运行

相机已启动，ROS/工作区环境已 source：

```bash
./usv_panorama/tools/selfcal/run_selfcal.sh /path/to/new/output
```

默认使用 A 模式：抓三路 `image_pano/compressed` 1280×1024，不打断 pano。

脚本执行：

1. 检查三路相机 topic 和 publisher；
2. 抓 12 组同步 triplets；
3. 读取驱动原生内参；
4. 按抓图分辨率缩放内参，估计 R；
5. 生成 1280×1024 的 pano 内参；
6. 在输出目录写草稿。

相机未启动或 topic 不全时，脚本退出码 2，不启动相机。

## A / B 采集模式

| 模式 | 数据源 | 自标定分辨率 | pano |
|---|---|---|---|
| A（默认） | `image_pano/compressed` | 1280×1024 | 不停 |
| B | `image_raw` | 1920×1536 | 必须先停 pano |

A 模式：

```bash
SELF_CAL_SOURCE=pano ./usv_panorama/tools/selfcal/run_selfcal.sh /path/to/out
```

B 模式：

```bash
SELF_CAL_SOURCE=raw ./usv_panorama/tools/selfcal/run_selfcal.sh /path/to/out
```

B 模式下全分辨率 raw 与 pano/H264 同时发布会拖慢抓图并造成 skew 过大。运行 B 前先停止 `panorama_node`，抓完再启动。

## 亮度统计

统计当前 profile 下三路全图和重叠区亮度/色彩，不修改 profile：

```bash
python3 usv_panorama/tools/selfcal/brightness_stats.py \
  --triplets /path/to/triplets \
  --profile realboat_m8_20261211 \
  --out /path/to/brightness_report
```

输入 triplets 使用 A 模式抓取的 1280 图。输出：

```text
brightness_summary.json
brightness_report.md
```

报告包含每路全图 B/G/R/luma 中位数，以及 front-left / front-right 重叠区的中位数和比值。

## 内参转换

实船驱动发布 1920×1536 `image_raw` 和 1280×1024 `image_pano`。原生标定是 1920×1536。工具从同一份原生内参分别计算：

```text
原生 1920×1536
  ├─ s_capture = 抓图宽 / 1920   → 自标定
  └─ s_pano    = 1280 / 1920     → pano 用的 calib_1280
```

Scaramuzza 模型缩放：

```text
fx, fy, cx, cy *= s
a0 *= s
a1 不变
a2 /= s
a3 /= s²
a4 /= s³
```

宽高比不一致时直接报错。pano 的 1280 内参从原生内参计算，不从抓图内参二次缩放。

## 输出

```text
<out>/
  triplets/
    000_front.jpg
    000_left.jpg
    000_right.jpg
    ...
    meta.json
  capture_meta.json
  calib_1280/
    front_1280x1024.json
    left_1280x1024.json
    right_1280x1024.json
  panorama_extrinsics_selfcal.json
  calib_report.json
  report.md
  selfcal_meta.json
  panorama_selfcal.jpg
```

`panorama_extrinsics_selfcal.json` 的 intrinsic 路径是：

```text
calib_1280/front_1280x1024.json
```

pano 节点相对 `calib_json` 所在目录解析该路径。

`selfcal_meta.json` 记录驱动 YAML/内参路径、sha256、原生/抓图/pano 分辨率、缩放比例、多帧聚合摘要和质量门限结果。

`calib_report.json` 同时保留：

```text
best       单帧 inlier 最多结果（仅诊断）
aggregate  多帧共识旋转（真正写入 extrinsics 的 R）
quality    质量门限结果和阈值
```

输出是草稿。确认后把 `panorama_extrinsics_*.json` 和 `calib_1280/` 一起拷入 profile。

## 多帧聚合与质量门限

最终 R 不再使用单帧 best，而是对多帧 R 做加权共识：

```text
加权 medoid 种子
→ 保留 consensus_deg 内的帧
→ 加权 chordal mean 投影回 SO(3)
→ 迭代收敛
```

默认门限：

```text
consensus_deg = 1.5°
min_consensus = 3
min_inliers = 30
min_consensus_ratio = 0.5
max_consensus_std_deg = 1.0°
```

任一 pair 不满足时，只写 `calib_report.json` / `report.md`，不写 extrinsics 和 calib，并返回非零退出码。诊断草稿可显式传 `--allow-low-quality`（或 `SELF_CAL_ALLOW_LOW_QUALITY=1`），此时 extrinsics source 会标记 `LOW-QUALITY DRAFT`。

## masks

自标定默认**不使用 mask**（与旧标定脚本 `MASK = ""` 一致），不会自动发现或使用 `usv_vision/config/masks`。

只有显式指定时才启用：

```bash
SELF_CAL_MASKS_DIR=/path/to/masks ./usv_panorama/tools/selfcal/run_selfcal.sh /path/to/out
```

或直接给 `panorama_selfcal.py` 传 `--masks-dir`。`--no-masks` / `SELF_CAL_NO_MASKS=1` 保留为兼容开关，当前行为与默认一致。

## 离线回归

使用已有 triplets，跳过 ROS/相机检查：

```bash
SELF_CAL_TRIPLETS=/path/to/triplets \
SELF_CAL_NAME=offline_test \
./usv_panorama/tools/selfcal/run_selfcal.sh /path/to/new/output
```

室内 profile：

```bash
SELF_CAL_PROFILE=indoor_1280_full \
SELF_CAL_NO_MASKS=1 \
SELF_CAL_TRIPLETS=/path/to/indoor/triplets \
./usv_panorama/tools/selfcal/run_selfcal.sh /path/to/new/output
```

默认 profile 是 `realboat_m8_20261211`，输出沿用该 profile 的 canvas（pitch/feather），只替换 R 和 intrinsic 路径。`seam_right_bias_deg` 保持运行 YAML 参数，工具不改它。

离线运行时，`triplets/` 保留在 `SELF_CAL_TRIPLETS` 指定的位置，输出目录只复制 `capture_meta.json`（存在时）。

## 依赖

ROS 2 Humble 提供 `rclpy` 和 `sensor_msgs`。Python 依赖：

```bash
python3 -m pip install -r usv_panorama/tools/selfcal/requirements.txt
```

离线自标定需要 `numpy`、`opencv-python`、`PyYAML`。

## 直接调用

```bash
python3 usv_panorama/tools/selfcal/panorama_selfcal.py \
  --triplets /data/triplets \
  --out /data/out \
  --driver-config usv_vision_gmsl_cpp/config \
  --canvas-from usv_panorama/profiles/realboat_m8_20261211/panorama_extrinsics_boat_1280_full.json \
  --pano-width 1280 --pano-height 1024 \
  --max 12
```

完整参数用 `--help`。正常使用走 `run_selfcal.sh`，只暴露输出目录。

## 失败条件

- 没有 `ros2`：先 source ROS/工作区环境。
- 缺少相机 topic/publisher：先启动现有相机 launch；工具不启动相机。
- 同步 triplets 少于 N 组：capture 退出码 1，不进入自标定。
- 驱动内参与抓图宽高比不一致：直接报错。
- 某一对 SIFT 匹配少于 12：自标定失败；重新选择有纹理的静态场景。

## 范围

只估计 R 和覆盖。内参不优化。pano 运行时使用生成的 1280 内参，不做 C++ 动态缩放。
