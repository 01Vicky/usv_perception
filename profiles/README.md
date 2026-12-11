# 实船参数 profiles

## realboat_m8_20261211

当前主观较合适的接缝版本：

```yaml
feather_deg: 8.0
seam_right_bias_deg: -8.0
sync_slop_ms: 30.0
max_age_ms: 200.0
latest_fallback: false
```

## realboat_baseline

原版基线：

```yaml
feather_deg: 8.0
seam_right_bias_deg: 0.0
sync_slop_ms: 30.0
max_age_ms: 200.0
latest_fallback: false
```

## 使用

把对应目录里的 YAML 作为 `panorama_node` 的 `--params-file`，JSON/calib 路径保持仓库内相对/绝对路径时需自行确认。  
实船配置当前默认是 m8。

## indoor_1280_full

室内公共 72.4° full 配置，使用室内 1280 内参。

## indoor_1280_34

室内 34° 裁切基线，输出约 2784×552。

## 路径约定

profile 建议从仓库根目录启动：

```bash
ros2 launch usv_panorama panorama.launch.py \
  params_file:=profiles/indoor_1280_full/panorama_indoor_1280_full.yaml
```

profile 内的 `calib_json` 和 intrinsic 路径相对仓库根目录/所在 profile；pano 节点会把相对 intrinsic 解析到 calib_json 所在目录。

## 自标定

自标定工具在 `usv_panorama/tools/selfcal/`，默认从驱动包读取原生内参：

```text
usv_vision_gmsl_cpp/config/calib/
```

一键运行只写指定输出目录，不自动覆盖本目录下的 profile。人工确认输出后再把 `panorama_extrinsics_*.json` 和 `calib_1280/` 拷入对应 profile。
