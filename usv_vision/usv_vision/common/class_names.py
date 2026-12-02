"""类别名解析：engine 里没带 names 时，别让 class_name 退化成 class0/class1…

背景：ultralytics 加载 TensorRT engine 时，如果 engine 里没有 `names` 元数据
（例如用 trtexec 直接从 ONNX 构建、或导出时没带 metadata），会自动兜底成
`{i: "class{i}" for i in range(999)}`。这时上游 yaml 里的 `class_name_allowlist`
按字符串匹配会永远匹配不上，表现成"模型什么都没检出"。

解析优先级（由可靠到弱）：
  1) engine-metadata：engine 里真有 names（`YOLO(...).export(format="engine")` 通常带）
  2) sidecar：与 engine 同名的 `<engine>.json` / `<stem>.names.json`（导出脚本会写）
  3) coco-fallback：engine 类别数正好 80 时，用 COCO 80 类表（顺序固定，见下）
  4) none：都不满足 → 保留 classN 占位，并在日志里明确告警

COCO 顺序来自 ultralytics `cfg/datasets/coco.yaml`，是固定的，不是每次导出才产生。
"""

import json
import os
from typing import Dict, Optional, Tuple

# COCO 80 类（顺序即 id）：0 person … 8 boat … 56 chair … 62 tv
COCO_NAMES: Tuple[str, ...] = (
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
    "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
    "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
    "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
    "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
    "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup",
    "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
    "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear", "hair drier",
    "toothbrush",
)


def looks_like_placeholder(names) -> bool:
    """ultralytics 兜底出来的 {i: class{i}}（i 从 0 连续，常见长度 999）。"""
    if not isinstance(names, dict) or not names:
        return True
    for idx, name in names.items():
        text = str(name)
        if not (text.startswith("class") and text[5:].lstrip("-").isdigit()):
            return False
        if int(text[5:]) != int(idx):
            return False
    return True


def engine_class_count(engine_path: str) -> Optional[int]:
    """从 engine 的 output0 形状推类别数（1, 4+nc, N）→ nc；失败返回 None。"""
    try:
        import tensorrt as trt  # noqa: PLC0415

        with open(engine_path, "rb") as fh:
            runtime = trt.Runtime(trt.Logger(trt.Logger.ERROR))
            engine = runtime.deserialize_cuda_engine(fh.read())
        if engine is None:
            return None
        for i in range(engine.num_io_tensors):
            name = engine.get_tensor_name(i)
            if engine.get_tensor_mode(name) == trt.TensorIOMode.OUTPUT:
                shape = tuple(engine.get_tensor_shape(name))
                if len(shape) == 3 and shape[1] > 4:
                    return int(shape[1]) - 4
    except Exception:  # noqa: BLE001
        return None
    return None


def sidecar_candidates(engine_path: str):
    """与 engine 同名/同目录的 names json 候选路径。"""
    if not engine_path:
        return []
    stem, _ = os.path.splitext(engine_path)
    return [stem + ".names.json", engine_path + ".names.json", stem + ".json"]


def load_sidecar(engine_path: str) -> Optional[Dict[int, str]]:
    for path in sidecar_candidates(engine_path):
        if not os.path.isfile(path):
            continue
        try:
            with open(path, "r", encoding="utf-8") as fh:
                data = json.load(fh)
        except Exception:  # noqa: BLE001
            continue
        raw = data.get("names", data) if isinstance(data, dict) else None
        if not isinstance(raw, dict):
            continue
        names = {}
        for key, value in raw.items():
            try:
                names[int(key)] = str(value)
            except (TypeError, ValueError):
                continue
        if names:
            return names
    return None


def resolve_class_names(engine_path: str, model_names) -> Tuple[Dict[int, str], str]:
    """返回 (names, source)。source ∈ engine-metadata / sidecar / coco-fallback(nc=80) / none。"""
    if isinstance(model_names, dict) and model_names and not looks_like_placeholder(model_names):
        return dict(model_names), "engine-metadata"

    side = load_sidecar(engine_path)
    if side:
        return side, "sidecar"

    nc = engine_class_count(engine_path)
    if nc == len(COCO_NAMES):
        return {i: name for i, name in enumerate(COCO_NAMES)}, f"coco-fallback(nc={nc})"

    return {}, "none" if nc is None else f"none(nc={nc})"
