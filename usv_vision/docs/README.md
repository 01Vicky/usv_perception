# usv_vision 文档索引

## 当前文档

| 内容 | 文档 |
|---|---|
| 包入口、启动方式、YOLO/推流 | [../README.md](../README.md) |
| 参数含义、默认值、资源影响 | [parameters.md](parameters.md) |
| 图像链路与模块职责 | [architecture.md](architecture.md) |
| 蒙板生成和使用 | [mask_usage.md](mask_usage.md) |
| Jetson 部署 | [jetson_deploy.md](jetson_deploy.md) |
| 板上运行命令 | [命令手册.md](命令手册.md) |

## 历史测量与评估

以下文档保留测量日期和原始结论，不代表当前默认参数。当前默认值见 [parameters.md](parameters.md)。

| 内容 | 文档 |
|---|---|
| 2026-11-07 图像链路对比 | [image_link_ab_results.md](image_link_ab_results.md) |
| 变体对照账本 | [variant_benchmark_log.md](variant_benchmark_log.md) |
| 零拷贝评估 | [image_link_zero_copy_assessment.md](image_link_zero_copy_assessment.md) |
| 2026-11-07 性能报告 | [视觉链路性能优化报告261107.md](视觉链路性能优化报告261107.md) |
| 2026-11-11 性能报告 | [视觉链路性能优化报告261111.md](视觉链路性能优化报告261111.md) |
| 早期 bring-up | [archive/legacy_bringup.md](archive/legacy_bringup.md) |
| 二阶段测试流程（脚本不在当前分支） | [archive/vision_test_plan.md](archive/vision_test_plan.md) |
| 一次性命令与排查记录 | [archive/](archive/) |

## 脚本

当前分支的脚本在 `usv_vision/scripts/`。`vision_test/` 不在本仓库。

| 脚本 | 作用 |
|---|---|
| `preflight_check.sh` | 板端配置、设备、标定、engine 检查 |
| `board_bringup_probe.sh` | 板端环境探测 |
| `check_image_qos_backpressure.py` | reliable 发布 + GUI 订阅反压测试 |
| `jetson_image_chain_test.sh` | 图像链路一键验收 |
| `image_chain_rollout.sh` | 按阶段切换采集/识别配置 |
| `record_variant.sh` | 资源采样并写入变体账本 |
| `jetson_collect_benchmarks.sh` | 统一性能测量 |
| `gmsl_health_check.sh` | GMSL 相机链路检查 |
| `verify_mask_recognition.py` | 蒙板开关对推理结果的影响 |
| `capture_mask_frame.py` / `make_mask.py` / `draw_mask.py` | 蒙板工具 |
| `gmsl_to_rtsp.sh` / `gmsl_to_rtmp.sh` | 独立推流脚本 |
