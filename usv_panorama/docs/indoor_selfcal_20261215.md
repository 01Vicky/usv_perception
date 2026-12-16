# 室内自标定记录（2026-12-15）

- 平台：室内 `cczh-desktop`（`nvidia@192.168.0.122`）
- workspace：`/home/nvidia/vision_test_m10_20261214`
- profile：`indoor_1280_full`（未修改）
- 模式：仅启动相机 `stream_mode:=off`；pano/mediamtx 停止

## 自标定草稿

```text
A（image_pano 1280×1024）：12/12 triplets，skew 6.31–27.58 ms
  front-left  yaw -45.73°±1.41°，pitch 2.39°±0.88°，roll 0.15°±1.88°，rmse 0.339°
  front-right yaw  31.46°±0.73°，pitch -1.15°±0.81°，roll -3.78°±1.17°，rmse 0.258°
  overlap：left-front 51.11°，front-right 62.26°

B（image_raw 1920×1536）：12/12 triplets，skew 6.06–28.04 ms
  front-left  yaw -45.18°±1.60°，pitch 2.73°±0.90°，roll -0.81°±1.98°，rmse 0.344°
  front-right yaw  31.65°±0.06°，pitch -1.46°±0.20°，roll -4.16°±0.26°，rmse 0.231°
  overlap：left-front 51.24°，front-right 62.38°
```

- A/B 一致性：left `0.193°`，right `0.843°`
- 当前连续覆盖：约 `173.1°`（`-93.85° .. 79.24°`）
- 输出为草稿，未覆盖 `profiles/indoor_1280_full`
- 注意：新 R 与现用 indoor profile 差异较大（A：left `6.300°`、right `1.854°`），使用前需人工确认。

## 后续覆盖需求记录

后续可能要求覆盖 **>225°**。本次不调整，仅记录。基于当前视角的纯安装角估算：

```text
225°：left 向外 +18.65°，right 向外 +33.26°
      调整后 overlap：left-front 32.46°，front-right 29.00°
240°：left 向外 +26.15°，right 向外 +40.76°
      调整后 overlap：left-front 24.96°，front-right 21.50°
```

>225° 方案还需单独评估投影/FOV、canvas 尺寸、重叠区、seam/feather、标定与 H264 输出尺寸；不能只改安装角或直接覆盖 profile。

完整证据与报告保存在测试板 evidence 目录及本地备份 `backup/indoor_selfcal_20261215/`。

## 重测（24 组 triplet）与感光测试

```text
B1（raw）：left center -44.39°，right 30.74°
B2（raw）：left center -46.32°，right 29.05°
A （pano）：left center -46.04°，right 29.02°
```

- B2 与 A 相差 `0.28°/0.08°`，但 B1 与 B2/A 相差 `2.6–3.2°`；front-right inliers 只有 `21–24`。自标定仍不够稳定，不能直接采用。
- 同一帧旧 profile/A/B 渲染对比：几何差异较细微，感光差异更明显。
- 24 组内三路自动曝光稳定（std < 0.1），启动约 5 秒已收敛，不是漂移；差异为系统性：`front 110.19，left 117.98（+7.1%），right 106.15（-3.7%）`。
- `front-left` overlap 亮度比（left/front）= `1.225`，BGR 比 `1.278/1.277/1.104`；左相机重叠区更亮且偏蓝绿。
- 当前驱动 YAML 没有曝光/增益/AWB 参数，需在驱动/SDK 或 pano photometric 层另行验证。
- profile / 驱动 config+calib / masks / installed profile 哈希未变；未覆盖任何 profile。

## 新工具修复与测试机验证（2026-12-15）

修复内容：

- 自标定默认不再自动发现/使用 mask；只有显式 `--masks-dir` 才启用，和旧脚本 `MASK = ""` 对齐。
- 最终 R 改为多帧加权共识聚合（medoid seed + consensus + chordal mean），不再直接采用单帧 best。
- 新增质量门限：`min_inliers=30`、`min_consensus_ratio=0.5`、`max_consensus_std_deg=1.0°`、`min_consensus=3`；失败只写报告，不写 extrinsics/calib。
- `calib_report.json` 保留 `best`（诊断）并新增 `aggregate` / `quality`；`--allow-low-quality` 仅用于显式诊断草稿。

测试机（无 mask）结果：

```text
B24 gate ：left -46.38°/1.67°/2.21°，right 30.05°/-0.19°/-2.70°，consensus 24/24，inliers 71.6/62.8
B24 #2   ：left -46.42°/1.69°/2.29°，right 29.93°/-0.15°/-2.63°，consensus 24/24，inliers 78.9/64.4
A24      ：left -46.49°/1.70°/2.19°，right 29.93°/-0.15°/-2.67°，consensus 24/24，inliers 84.9/71.1
```

三轮重复性约 0.1° 量级，质量门通过；仍与旧 profile（left `-47.51°/0.36°/4.03°`，right `30.48°/0.07°/-3.32°`）有约 0.5–1.8° 的几何差异，继续保持旧 profile 为基线。

## 旧标定确认

旧 profile R 的来源已确认：

- 旧脚本：`/home/cczh/usv_ws_m10/scripts/panorama/panorama_proto_indoor2_swapped.py`
- 旧数据：`/home/cczh/usv_ws_m10/data/panorama_test_indoor2_swapped/`，12 组 **1920×1536 raw JPEG**
- 旧脚本 `MASK = {c: "" for c in CAMS}`，即无 mask
- 旧报告：`front-left yaw -47.50°±0.17°`、`front-right yaw 30.46°±0.04°`，inliers 54/50
- 旧 `indoor_1280_full`、`indoor_1280_34`、`indoor_swapped_1280` 使用同一份 R；full 只扩展垂直 canvas 到 72.38°
- 旧 profile 的 left/right R 与旧报告选中的 best triplet 一致

因此旧标定效果好的主要原因是：**原始 1920×1536 分辨率、无 mask、12 组高 inlier 稳定数据，且 R 被固定复用**。旧 JSON 中写的 `image_pano 1280x1024` 与实际旧数据尺寸不一致，实际估计使用的是 raw 1920。
