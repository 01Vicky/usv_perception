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
