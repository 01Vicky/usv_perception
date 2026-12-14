#!/usr/bin/env python3
"""Measure per-camera and overlap brightness for panorama triplets.

This is a diagnostic tool only.  It reads the current profile R/intrinsics,
builds camera angle-domain masks, and reports full-frame and overlap RGB/luma
statistics.  It does not modify profiles or write photometric gains.

Typical use with the default A capture source:

  benchmark_triplets/
    000_front.jpg
    000_left.jpg
    000_right.jpg
    ...

  python3 brightness_stats.py \
    --triplets benchmark_triplets \
    --profile realboat_m8_20261211 \
    --out brightness_report
"""
import argparse
import glob
import json
import os
import sys
from pathlib import Path

import cv2
import numpy as np

# The capture/self-calibration helpers live next to this file.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from panorama_selfcal import Fisheye  # noqa: E402

CAMS = ["front", "left", "right"]
PAIRS = [("front-left", "front", "left"), ("front-right", "front", "right")]


def _jsonable(value):
    if isinstance(value, dict):
        return {k: _jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(v) for v in value]
    if isinstance(value, (np.floating, np.integer)):
        return float(value)
    return value


def _find_profile_dir(profile):
    p = Path(profile).expanduser()
    if p.is_dir():
        return p.resolve()
    package_root = Path(__file__).resolve().parents[2]
    candidates = [package_root / "profiles" / profile]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(
            Path(get_package_share_directory("usv_panorama")) / "profiles" / profile
        )
    except Exception:
        pass
    for candidate in candidates:
        if candidate.is_dir():
            return candidate.resolve()
    raise FileNotFoundError(f"profile not found: {profile}")


def _load_profile(profile_dir):
    files = sorted(Path(profile_dir).glob("panorama_extrinsics_*.json"))
    if len(files) != 1:
        raise RuntimeError(
            f"expected one panorama_extrinsics_*.json in {profile_dir}, found {len(files)}"
        )
    calib_json = files[0]
    data = json.loads(calib_json.read_text(encoding="utf-8"))
    cams = {}
    for cam in CAMS:
        item = data["cameras"][cam]
        intrinsic = Path(item["intrinsic"])
        if not intrinsic.is_absolute():
            intrinsic = calib_json.parent / intrinsic
        cams[cam] = Fisheye(str(intrinsic))
    Rmap = {
        cam: np.array(data["cameras"][cam]["R"], dtype=np.float64).reshape(3, 3)
        for cam in CAMS
    }
    return calib_json, cams, Rmap


def _angle_maps(cam, R, f_a=300.0, aw=640, ah=512):
    """Build per-camera angle maps with the profile R applied."""
    u0 = (aw - 1) / 2.0
    v0 = (ah - 1) / 2.0
    uu, vv = np.meshgrid(
        np.arange(aw, dtype=np.float64), np.arange(ah, dtype=np.float64)
    )
    yaw = (uu - u0) / f_a
    pitch = (vv - v0) / f_a
    b = np.stack(
        [np.sin(yaw) * np.cos(pitch), np.sin(pitch), np.cos(yaw) * np.cos(pitch)],
        axis=-1,
    )
    bi = b @ R
    mx, my = cam.project(bi)
    valid = (
        np.isfinite(mx)
        & np.isfinite(my)
        & (mx >= 0)
        & (mx <= cam.W - 1)
        & (my >= 0)
        & (my <= cam.H - 1)
    )
    mx = np.nan_to_num(mx, nan=-1.0).astype(np.float32)
    my = np.nan_to_num(my, nan=-1.0).astype(np.float32)
    return mx, my, valid


def _stats(flat):
    flat = np.asarray(flat, dtype=np.float64)
    if flat.size == 0:
        return None
    b, g, r = flat[:, 0], flat[:, 1], flat[:, 2]
    luma = 0.114 * b + 0.587 * g + 0.299 * r
    return {
        "mean_bgr": [float(x) for x in flat.mean(axis=0)],
        "median_bgr": [float(x) for x in np.median(flat, axis=0)],
        "mean_luma": float(luma.mean()),
        "median_luma": float(np.median(luma)),
        "p95_luma": float(np.percentile(luma, 95)),
        "std_luma": float(luma.std()),
        "clip_pct": float(np.mean(np.any(flat >= 250.0, axis=1)) * 100.0),
    }


def _load_triplets(base, max_n):
    base = Path(base)
    fronts = sorted(glob.glob(str(base / "*_front.jpg")))
    out = []
    for front in fronts:
        idx = Path(front).name.split("_", 1)[0]
        paths = {cam: base / f"{idx}_{cam}.jpg" for cam in CAMS}
        if all(p.is_file() for p in paths.values()):
            out.append((idx, paths))
        if len(out) >= max_n:
            break
    if not out:
        raise FileNotFoundError(f"no complete triplets under {base}")
    return out


def _angle_image(img, mx, my, valid):
    out = cv2.remap(
        img, mx, my, cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT, borderValue=0,
    )
    out[~valid] = 0
    return out


def _ratio(a, b):
    if a is None or b is None or a <= 1e-9:
        return None
    return float(b / a)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--triplets", required=True)
    ap.add_argument("--profile", default="realboat_m8_20261211")
    ap.add_argument("--out", required=True)
    ap.add_argument("--max", type=int, default=12)
    ap.add_argument("--f-a", type=float, default=300.0)
    args = ap.parse_args()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    profile_dir = _find_profile_dir(args.profile)
    calib_json, cams, Rmap = _load_profile(profile_dir)
    triplets = _load_triplets(args.triplets, args.max)

    maps = {
        cam: _angle_maps(cams[cam], Rmap[cam], f_a=args.f_a)
        for cam in CAMS
    }
    per_triplet = []
    for idx, paths in triplets:
        imgs = {cam: cv2.imread(str(paths[cam])) for cam in CAMS}
        if any(v is None for v in imgs.values()):
            raise RuntimeError(f"cannot read triplet {idx}")
        angle = {}
        valid = {}
        for cam in CAMS:
            mx, my, v = maps[cam]
            angle[cam] = _angle_image(imgs[cam], mx, my, v)
            valid[cam] = v
        entry = {"idx": idx, "full": {}, "overlap": {}}
        for cam in CAMS:
            entry["full"][cam] = _stats(imgs[cam].reshape(-1, 3))
        for name, a, b in PAIRS:
            mask = valid[a] & valid[b]
            if int(mask.sum()) < 50:
                continue
            sa = _stats(angle[a][mask])
            sb = _stats(angle[b][mask])
            entry["overlap"][name] = {
                "pixels": int(mask.sum()),
                "a": sa,
                "b": sb,
                "ratio_b_over_a_luma": _ratio(
                    sa["median_luma"] if sa else None,
                    sb["median_luma"] if sb else None,
                ),
                "ratio_b_over_a_bgr": [
                    _ratio(x, y)
                    for x, y in zip(
                        sa["median_bgr"] if sa else [],
                        sb["median_bgr"] if sb else [],
                    )
                ],
            }
        per_triplet.append(entry)

    def agg(path):
        vals = []
        for entry in per_triplet:
            value = entry
            for key in path:
                if isinstance(value, dict) and key in value:
                    value = value[key]
                elif isinstance(value, (list, tuple)) and isinstance(key, int):
                    value = value[key]
                else:
                    value = None
                    break
            if isinstance(value, (int, float)):
                vals.append(float(value))
        return float(np.median(vals)) if vals else None

    summary = {
        "profile": str(profile_dir),
        "calib_json": str(calib_json),
        "triplets": str(Path(args.triplets).resolve()),
        "count": len(per_triplet),
        "full_median_luma": {
            cam: agg(["full", cam, "median_luma"]) for cam in CAMS
        },
        "full_median_bgr": {
            cam: [agg(["full", cam, "median_bgr", i]) for i in range(3)]
            for cam in CAMS
        },
        "overlap": {},
        "per_triplet": per_triplet,
    }
    for name, a, b in PAIRS:
        summary["overlap"][name] = {
            "ratio_luma": agg(["overlap", name, "ratio_b_over_a_luma"]),
            "ratio_bgr": [
                agg(["overlap", name, "ratio_b_over_a_bgr", i]) for i in range(3)
            ],
            "median_luma_a": agg(["overlap", name, "a", "median_luma"]),
            "median_luma_b": agg(["overlap", name, "b", "median_luma"]),
        }

    with open(out / "brightness_summary.json", "w", encoding="utf-8") as f:
        json.dump(_jsonable(summary), f, indent=2, ensure_ascii=False)
        f.write("\n")

    lines = [
        "# Panorama brightness statistics",
        "",
        f"- Profile: `{profile_dir}`",
        f"- Calib: `{calib_json}`",
        f"- Triplets: {len(per_triplet)}",
        "",
        "## Full-frame median",
        "",
        "| camera | B | G | R | luma |",
        "|---|---:|---:|---:|---:|",
    ]
    for cam in CAMS:
        bgr = summary["full_median_bgr"][cam]
        lines.append(
            f"| {cam} | {bgr[0]:.2f} | {bgr[1]:.2f} | {bgr[2]:.2f} | "
            f"{summary['full_median_luma'][cam]:.2f} |"
        )
    lines.extend(["", "## Overlap ratios (b/a)", ""])
    for name, item in summary["overlap"].items():
        ratio = "n/a" if item["ratio_luma"] is None else f"{item['ratio_luma']:.4f}"
        a_luma = "n/a" if item["median_luma_a"] is None else f"{item['median_luma_a']:.2f}"
        b_luma = "n/a" if item["median_luma_b"] is None else f"{item['median_luma_b']:.2f}"
        bgr = [
            "n/a" if x is None else f"{x:.4f}"
            for x in item["ratio_bgr"]
        ]
        lines.append(
            f"- **{name}**: luma={ratio}, BGR={bgr}, "
            f"median luma a={a_luma}, b={b_luma}"
        )
    with open(out / "brightness_report.md", "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"wrote {out / 'brightness_summary.json'}")
    print(f"wrote {out / 'brightness_report.md'}")
    print("\n".join(lines))


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
