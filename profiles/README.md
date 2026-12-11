# 机器配置 profiles

`usv_panorama/config/` 只放默认示例；每台机器的实际参数放在本目录。

## 约定

- 原生内参唯一来源：`usv_vision_gmsl_cpp/config/calib/`。
- pano 使用从原生内参生成的 `calib_1280/`；该目录是派生文件，不手工编辑。
- profile 内的 `calib_json` 和 intrinsic 路径相对仓库根目录或 profile 目录解析。
- 从仓库根目录启动，profile 命令才能按相对路径找到配置。

## 当前 profile

| 目录 | 用途 |
|---|---|
| `realboat_m8_20261211/` | 实船当前版本，m8 接缝 |
| `realboat_baseline/` | 实船原版参数，`seam_right_bias_deg=0` |
| `indoor_1280_full/` | 室内 1280 公共全画布 |
| `indoor_1280_34/` | 室内 1280 34° 裁切 |

### realboat_m8_20261211

```yaml
feather_deg: 8.0
seam_right_bias_deg: -8.0
sync_slop_ms: 30.0
max_age_ms: 200.0
latest_fallback: false
```

### realboat_baseline

```yaml
feather_deg: 8.0
seam_right_bias_deg: 0.0
sync_slop_ms: 30.0
max_age_ms: 200.0
latest_fallback: false
```

## 启动

```bash
ros2 launch usv_panorama panorama.launch.py \
  params_file:=profiles/realboat_m8_20261211/panorama_boat_1280_full.yaml
```

室内：

```bash
ros2 launch usv_panorama panorama.launch.py \
  params_file:=profiles/indoor_1280_full/panorama_indoor_1280_full.yaml
```

## 自标定

自标定工具在 `usv_panorama/tools/selfcal/`，默认从驱动包读取原生内参：

```text
usv_vision_gmsl_cpp/config/calib/
```

一键运行只写指定输出目录，不自动覆盖本目录下的 profile。输出人工确认后，把 `panorama_extrinsics_*.json` 和 `calib_1280/` 一起拷入对应 profile。
