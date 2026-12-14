# 全景资源测试与待优化项（2026-12-14）

测试版本：`e264d39`。测试环境为三路相机 + pano + 内置 H264，ROS_DOMAIN_ID=77。

## 基线

```text
pano：3019×1317，30fps
pano H264：3008×1312@30
pano CPU：约 159%
front camera CPU：约 118%
left camera CPU：约 74%
right camera CPU：约 76%
```

## 结论

### 前视 CPU

前视高负载主要来自 `image_pano` 的 1280×1024 JPEG Q95 CPU 编码，不是 QoS：

```text
front image_qos 改 best_effort/depth1：118% → 119%
关闭 front image_pano：118% → 36%
```

`NVJPG1` 当前为 OFF，JPEG 编码走 `cv::imencode`。

### pano 全分辨率 ROS 输出

已增加：

```yaml
publish_only_when_subscribed: true
```

行为：

```text
无订阅者：不构造/不拷贝/不发布 3019×1317 BGR
订阅：下一帧恢复
取消订阅：停止
H264：不受影响
```

实测 pano CPU：

```text
旧代码：约 159%
新代码无订阅：约 146–157%
pano H264 关闭：约 115–127%
```

该项功能正确，但 CPU 收益只有几个百分点。pano 主要开销在 H264/BGRA/CUDA/JPEG 解码路径。

## 待优化

```text
P0 pano H264 前 BGR→BGRA 转换
P1 front image_pano JPEG Q95 → Q90/85
P2 三路相机 H264 常开成本测试
P3 pano CUDA/JPEG 解码路径
P4 后续 photometric/感光
```

## 约束

```text
当前 m8 参数不动
当前 profiles 不覆盖
不改非视觉包
全分辨率 ROS 图保持按订阅发布
```
