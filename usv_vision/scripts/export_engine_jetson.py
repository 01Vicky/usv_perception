#!/usr/bin/env python3
"""export_engine_jetson.py —— 在 Jetson 上把 .pt 导成 TensorRT engine，并写出类别名 sidecar。

为什么要有 sidecar：engine 里不一定带 names（trtexec 从 ONNX 构建的就不带），
ultralytics 读不到时会兜底成 class0/class1…，导致 yaml 的 class_name_allowlist 全部落空。
本脚本把 `pt.names` 原样写成与 engine 同名的 `<engine_stem>.names.json`，
识别节点会优先读它（顺序与权重完全一致，不会错配）。

用法：
  # 正常导出（engine + sidecar）
  python3 export_engine_jetson.py --model model/yolo11n.pt \
      --out model/jetson/yolo11n_fp16_640.engine

  # 手上已有 engine，只补 names sidecar（不重新导）
  python3 export_engine_jetson.py --model model/yolo11n.pt \
      --out model/jetson/yolo11n_fp16_640.engine --names-only

  # 指定 imgsz / fp32 / 不写 sidecar
  python3 export_engine_jetson.py --model best.pt --imgsz 640 --no-half --no-sidecar
"""

import argparse
import datetime as dt
import json
import os
import shutil
import sys


def parse_args():
    ap = argparse.ArgumentParser(description="导 TensorRT engine + 写类别名 sidecar")
    ap.add_argument("--model", required=True, help=".pt 权重（相对当前目录或绝对路径）")
    ap.add_argument("--out", required=True, help="目标 engine 路径，如 model/jetson/yolo11n_fp16_640.engine")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--half", dest="half", action="store_true", default=True)
    ap.add_argument("--no-half", dest="half", action="store_false")
    ap.add_argument("--device", default="0")
    ap.add_argument("--names-only", action="store_true", help="只写 sidecar，不导出 engine")
    ap.add_argument("--no-sidecar", dest="sidecar", action="store_false", default=True)
    return ap.parse_args()


def load_names(pt_path: str):
    from ultralytics import YOLO  # 延迟导入，--names-only 时也走同一条路

    model = YOLO(pt_path)
    names = getattr(model, "names", {}) or {}
    return {int(k): str(v) for k, v in names.items()}


def main() -> int:
    args = parse_args()
    if not os.path.isfile(args.model):
        print(f"找不到权重: {args.model}", file=sys.stderr)
        return 2
    if not args.names_only and not os.path.isfile(args.model):
        return 2

    names = load_names(args.model)
    print(f"权重: {args.model}  类别数: {len(names)}")
    if names:
        sample = ", ".join(f"{i}:{n}" for i, n in list(names.items())[:5])
        print(f"  前几类: {sample}")

    out = args.out
    os.makedirs(os.path.dirname(os.path.abspath(out)) or ".", exist_ok=True)

    if not args.names_only:
        from ultralytics import YOLO

        print(f"导出 engine: imgsz={args.imgsz} half={args.half} device={args.device} …")
        model = YOLO(args.model)
        produced = model.export(format="engine", imgsz=args.imgsz,
                                half=args.half, device=args.device)
        produced = str(produced)
        if os.path.abspath(produced) != os.path.abspath(out):
            shutil.move(produced, out)
        print(f"engine: {out}  ({os.path.getsize(out)/1024/1024:.1f} MB)")
        meta = getattr(model, "ckpt_path", None)
        if meta:
            print(f"  源权重: {meta}")

    if args.sidecar:
        stem, _ = os.path.splitext(out)
        side = stem + ".names.json"
        payload = {
            "names": {str(k): v for k, v in names.items()},
            "nc": len(names),
            "source_model": os.path.abspath(args.model),
            "imgsz": args.imgsz,
            "half": bool(args.half),
            "created": dt.datetime.now().isoformat(timespec="seconds"),
            "note": "yolo_infer_node 会优先读本文件解析 class_name（优先于 COCO 兜底）",
        }
        with open(side, "w", encoding="utf-8") as fh:
            json.dump(payload, fh, ensure_ascii=False, indent=2)
        print(f"names sidecar: {side}（{len(names)} 类）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
