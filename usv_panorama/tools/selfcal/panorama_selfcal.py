#!/usr/bin/env python3
"""Offline R / coverage self-calibration for the three-camera panorama.

The driver package is the single source of native fisheye intrinsics.  This
tool reads the front/left/right camera YAML files from
``usv_vision_gmsl_cpp/config``, resolves their ``camera_info_url`` entries, and
scales the native intrinsics to the two resolutions that matter:

* the resolution of the captured triplets, for R estimation;
* the fixed panorama input resolution (default 1280x1024), for pano output.

If a ``--canvas-from`` JSON is supplied, its canvas and feather settings are
reused; only R and intrinsic paths are replaced.  Otherwise a canvas is derived
from the measured coverage.

No ROS and no changes to the running stack are required.
"""
import argparse
import hashlib
import json
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

CAMS = ["front", "left", "right"]


def polyval5(a, rho):
    return a[0] + a[1] * rho + a[2] * rho**2 + a[3] * rho**3 + a[4] * rho**4


class Fisheye:
    def __init__(self, path=None, data=None):
        if data is None:
            with open(path, encoding="utf-8") as f:
                d = json.load(f)
        else:
            d = data
        self.a = [float(x) for x in d["dist_coeffs"][0]]
        self.cx = float(d["principal_point"]["cx"])
        self.cy = float(d["principal_point"]["cy"])
        self.W = int(d["resolution"]["width"])
        self.H = int(d["resolution"]["height"])
        rho_max = 1.15 * math.hypot(
            max(self.cx, self.W - 1 - self.cx), max(self.cy, self.H - 1 - self.cy)
        )
        rho = np.linspace(0.0, rho_max, 8192)
        z = polyval5(self.a, rho)
        theta = np.arctan2(rho, z)
        order = np.argsort(theta)
        self.theta = theta[order]
        self.rho = rho[order]

    def unproject(self, u, v):
        u = np.asarray(u, dtype=np.float64)
        v = np.asarray(v, dtype=np.float64)
        dx = u - self.cx
        dy = v - self.cy
        rho = np.hypot(dx, dy)
        z = polyval5(self.a, rho)
        b = np.stack([dx, dy, z], axis=-1)
        b /= np.linalg.norm(b, axis=-1, keepdims=True)
        return b

    def project(self, b):
        b = np.asarray(b, dtype=np.float64)
        x, y, z = b[..., 0], b[..., 1], b[..., 2]
        s = np.hypot(x, y)
        theta = np.arctan2(s, z)
        rho = np.interp(theta, self.theta, self.rho, left=0.0, right=np.nan)
        scale = np.divide(rho, s, out=np.zeros_like(rho), where=s > 1e-12)
        return self.cx + x * scale, self.cy + y * scale


def make_angle_maps(cam, mask_path, f_a=300.0, aw=640, ah=512, mask_img=None):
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
    mx, my = cam.project(b)
    inside = (
        np.isfinite(mx)
        & np.isfinite(my)
        & (mx >= 0)
        & (mx <= cam.W - 1)
        & (my >= 0)
        & (my <= cam.H - 1)
    )
    mx = np.nan_to_num(mx, nan=-1.0).astype(np.float32)
    my = np.nan_to_num(my, nan=-1.0).astype(np.float32)
    m = mask_img
    if m is None:
        m = cv2.imread(mask_path, cv2.IMREAD_GRAYSCALE)
    if m is None:
        mask_angle = np.zeros((ah, aw), np.uint8)
    else:
        if (m.shape[1], m.shape[0]) != (cam.W, cam.H):
            m = cv2.resize(m, (cam.W, cam.H), interpolation=cv2.INTER_NEAREST)
        mask_angle = cv2.remap(
            m, mx, my, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=255
        )
    valid = inside & (mask_angle == 0)
    return {
        "mx": mx,
        "my": my,
        "valid": valid.astype(np.uint8),
        "u0": u0,
        "v0": v0,
        "f_a": f_a,
        "aw": aw,
        "ah": ah,
    }


def angle_image(img, mp):
    out = cv2.remap(
        img, mp["mx"], mp["my"], cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT, borderValue=0,
    )
    out[mp["valid"] == 0] = 0
    gray = cv2.cvtColor(out, cv2.COLOR_BGR2GRAY)
    gray = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
    return out, gray


def kp_bearings(kp, mp):
    if not kp:
        return np.zeros((0, 3))
    pts = np.array([p.pt for p in kp], dtype=np.float64)
    yaw = (pts[:, 0] - mp["u0"]) / mp["f_a"]
    pitch = (pts[:, 1] - mp["v0"]) / mp["f_a"]
    b = np.stack(
        [np.sin(yaw) * np.cos(pitch), np.sin(pitch), np.cos(yaw) * np.cos(pitch)],
        axis=-1,
    )
    return b


def kabsch(b_from, b_to, w=None):
    if w is None:
        H = b_from.T @ b_to
    else:
        H = (b_from * w[:, None]).T @ b_to
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    return Vt.T @ np.diag([1.0, 1.0, d]) @ U.T


def ang_err(b_to, pred):
    c = np.clip(np.sum(b_to * pred, axis=1), -1.0, 1.0)
    return np.arccos(c)


def estimate_rot(b_from, b_to, thr_deg=0.6, iters=5000, seed=0):
    n = len(b_from)
    if n < 10:
        return None
    rng = np.random.default_rng(seed)
    thr = math.radians(thr_deg)
    best = None
    for _ in range(iters):
        idx = rng.choice(n, 3, replace=False)
        R = kabsch(b_from[idx], b_to[idx])
        err = ang_err(b_to, b_from @ R.T)
        inl = err < thr
        if best is None or int(inl.sum()) > int(best[1].sum()):
            best = (R, inl)
    R, inl = best
    for _ in range(6):
        err = ang_err(b_to, b_from @ R.T)
        w = 1.0 / (1.0 + (err / thr) ** 2)
        w[~inl] = 0.0
        R = kabsch(b_from, b_to, w)
        inl = ang_err(b_to, b_from @ R.T) < thr
    err = ang_err(b_to, b_from @ R.T)
    rmse = math.degrees(math.sqrt(float(np.mean(err[inl] ** 2)))) if inl.any() else 999.0
    return {"R": R, "inliers": int(inl.sum()), "matches": n, "rmse_deg": rmse, "inl": inl}


def match_pair(des_a, des_b):
    if des_a is None or des_b is None or len(des_a) < 5 or len(des_b) < 5:
        return []
    bf = cv2.BFMatcher(cv2.NORM_L2)
    raw = bf.knnMatch(des_a, des_b, k=2)
    good = [m for m, nn in (p for p in raw if len(p) == 2) if m.distance < 0.75 * nn.distance]
    raw2 = bf.knnMatch(des_b, des_a, k=2)
    rev = {
        m.queryIdx: m.trainIdx
        for m, nn in (p for p in raw2 if len(p) == 2)
        if m.distance < 0.75 * nn.distance
    }
    return [m for m in good if rev.get(m.trainIdx) == m.queryIdx]


def rot_to_ypr(R):
    z = R @ np.array([0.0, 0.0, 1.0])
    yaw = math.degrees(math.atan2(z[0], z[2]))
    pitch = math.degrees(math.atan2(z[1], math.hypot(z[0], z[2])))
    x = R @ np.array([1.0, 0.0, 0.0])
    # roll: rotate the x-axis into the plane perpendicular to z; small-angle proxy
    roll = math.degrees(math.atan2(x[1], x[0]))
    return yaw, pitch, roll


def horizon_range(cam, R, mp, margin_px=10):
    uu, vv = np.meshgrid(
        np.arange(mp["aw"], dtype=np.float64), np.arange(mp["ah"], dtype=np.float64)
    )
    valid = mp["valid"].astype(bool).copy()
    if margin_px > 0:
        valid = cv2.erode(
            valid.astype(np.uint8), np.ones((margin_px * 2 + 1, margin_px * 2 + 1), np.uint8)
        ).astype(bool)
    yy, xx = np.where(valid)
    if len(yy) < 50:
        return None
    yaw = (xx - mp["u0"]) / mp["f_a"]
    pitch = (yy - mp["v0"]) / mp["f_a"]
    b = np.stack(
        [np.sin(yaw) * np.cos(pitch), np.sin(pitch), np.cos(yaw) * np.cos(pitch)],
        axis=-1,
    )
    bf = b @ R.T
    yaw_f = np.degrees(np.arctan2(bf[:, 0], bf[:, 2]))
    pitch_f = np.degrees(np.arctan2(bf[:, 1], np.hypot(bf[:, 0], bf[:, 2])))
    sel = np.abs(pitch_f) < 1.0
    if sel.sum() < 30:
        return None
    y = yaw_f[sel]
    p = pitch_f
    return {
        "yaw_min": float(np.percentile(y, 0.5)),
        "yaw_max": float(np.percentile(y, 99.5)),
        "pitch_min": float(np.percentile(p, 0.5)),
        "pitch_max": float(np.percentile(p, 99.5)),
    }


def build_weights(yaw_deg, centers, feather_deg=8.0):
    """1D Voronoi ownership with smoothstep feather. Returns (N,3)."""
    y = np.asarray(yaw_deg, dtype=np.float64)
    cL = 0.5 * (centers["left"] + centers["front"])
    cR = 0.5 * (centers["front"] + centers["right"])
    f = max(1e-3, feather_deg)

    def sstep(t):
        t = np.clip(t, 0.0, 1.0)
        return t * t * (3.0 - 2.0 * t)

    wL = sstep((cL + f / 2 - y) / f)
    wR = sstep((y - (cR - f / 2)) / f)
    wF = np.clip(1.0 - wL - wR, 0.0, 1.0)
    return np.stack([wF, wL, wR], axis=1)


def stitch(imgs, cams, maps, Rmap, ranges, idx, out_path,
           f_c=900.0, pitch_min=-18.0, pitch_max=26.0, feather=8.0):
    yaw_min = min(r["yaw_min"] for r in ranges.values()) - 1.0
    yaw_max = max(r["yaw_max"] for r in ranges.values()) + 1.0
    Wc = max(64, int(round(math.radians(yaw_max - yaw_min) * f_c)))
    v0 = -f_c * math.tan(math.radians(pitch_min))
    Hc = max(64, int(round(v0 + f_c * math.tan(math.radians(pitch_max)))))
    print(f"canvas: yaw [{yaw_min:.2f},{yaw_max:.2f}] {Wc}x{Hc}, v0={v0:.1f}")

    yaw = math.radians(yaw_min) + (np.arange(Wc) + 0.5) / f_c
    pitch = np.arctan((np.arange(Hc) - v0) / f_c)
    yy, pp = np.meshgrid(yaw, pitch)
    b = np.stack(
        [np.sin(yy) * np.cos(pp), np.sin(pp), np.cos(yy) * np.cos(pp)], axis=-1
    )

    centers = {}
    for c in CAMS:
        z = Rmap[c] @ np.array([0.0, 0.0, 1.0])
        centers[c] = math.degrees(math.atan2(z[0], z[2]))
    print("centers:", {k: round(v, 2) for k, v in centers.items()})
    w1 = build_weights(np.degrees(yaw), centers, feather)

    num = np.zeros((Hc, Wc, 3), np.float64)
    den = np.zeros((Hc, Wc), np.float64)
    for k, c in enumerate(CAMS):
        cam = cams[c]
        mp = maps[c]
        bi = b @ Rmap[c]  # row-vector form of R^T @ b_front: front -> camera
        mx, my = cam.project(bi)
        ok = (
            np.isfinite(mx) & np.isfinite(my)
            & (mx >= 0) & (mx <= cam.W - 1)
            & (my >= 0) & (my <= cam.H - 1)
        )
        mx = np.nan_to_num(mx, nan=-1.0).astype(np.float32)
        my = np.nan_to_num(my, nan=-1.0).astype(np.float32)
        src = cv2.remap(
            imgs[c], mx, my, cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT, borderValue=0,
        ).astype(np.float64)
        w = w1[None, :, k] * ok
        # a small vertical validity check: do not blend fully black border pixels
        w = w * (src.sum(axis=2) > 1.0)
        num += src * w[..., None]
        den += w

    out = np.zeros_like(num)
    good = den > 1e-9
    out[good] = num[good] / den[good][..., None]
    out = np.clip(out, 0, 255).astype(np.uint8)
    cv2.imwrite(out_path, out, [cv2.IMWRITE_JPEG_QUALITY, 95])
    print("wrote", out_path, out.shape)
    return out


def _load_json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def _write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(value, f, indent=2, ensure_ascii=False)
        f.write("\n")


def _sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def _find_driver_config(explicit):
    """Find <usv_vision_gmsl_cpp>/config without hardcoding a workspace path."""
    candidates = []
    if explicit:
        p = Path(explicit).expanduser()
        candidates.extend([p, p / "config"])
    env = os.environ.get("USV_VISION_GMSL_CPP_CONFIG")
    if env:
        candidates.append(Path(env))
    repo = Path(__file__).resolve().parents[3]
    candidates.append(repo / "usv_vision_gmsl_cpp" / "config")
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(Path(get_package_share_directory("usv_vision_gmsl_cpp")) / "config")
    except Exception:
        pass

    seen = set()
    for c in candidates:
        c = c.expanduser()
        if not c.is_dir():
            continue
        key = str(c.resolve())
        if key in seen:
            continue
        seen.add(key)
        yamls = [c / f"gmsl_camera_cpp_{cam}.yaml" for cam in CAMS]
        if (c / "calib").is_dir() and all(p.is_file() for p in yamls):
            return c.resolve()
    raise FileNotFoundError(
        "usv_vision_gmsl_cpp/config not found; pass --driver-config or "
        "set USV_VISION_GMSL_CPP_CONFIG"
    )


def _resolve_camera_info_url(config_dir, url):
    raw = str(url).strip()
    if raw.startswith("file://"):
        raw = raw[7:]

    candidates = []
    if raw.startswith("package://"):
        rest = raw.split("package://", 1)[1]
        parts = rest.split("/", 1)
        if len(parts) == 2 and parts[0] == "usv_vision_gmsl_cpp":
            candidates.append(config_dir.parent / parts[1])
    else:
        p = Path(raw)
        if p.is_absolute():
            candidates.append(p)
        else:
            candidates.extend([
                config_dir.parent / p,       # config/calib/... is relative to package root
                config_dir / p,              # calib/... is relative to config/
                config_dir / "calib" / p.name,
            ])

    for p in candidates:
        if p.is_file():
            return p.resolve()
    raise FileNotFoundError(f"camera_info_url not found: {url}")


def _load_driver_intrinsics(config_dir):
    """Return {cam: {yaml, path, data}} from the three driver camera YAMLs."""
    config_dir = Path(config_dir)
    result = {}
    for cam in CAMS:
        yaml_path = config_dir / f"gmsl_camera_cpp_{cam}.yaml"
        with open(yaml_path, encoding="utf-8") as f:
            doc = yaml.safe_load(f) or {}
        root = doc.get("/**", doc)
        params = root.get("ros__parameters", root)
        url = params.get("camera_info_url")
        if not url:
            raise ValueError(f"missing camera_info_url in {yaml_path}")
        intrinsic_path = _resolve_camera_info_url(config_dir, url)
        result[cam] = {
            "yaml": str(yaml_path.resolve()),
            "path": str(intrinsic_path),
            "data": _load_json(intrinsic_path),
        }
    return result


def _find_masks_dir(explicit):
    """Find optional <usv_vision>/config/masks used by the runtime masks."""
    candidates = []
    if explicit:
        candidates.append(Path(explicit).expanduser())
    env = os.environ.get("USV_VISION_MASKS")
    if env:
        candidates.append(Path(env).expanduser())
    repo = Path(__file__).resolve().parents[3]
    candidates.append(repo / "usv_vision" / "config" / "masks")
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(Path(get_package_share_directory("usv_vision")) / "config" / "masks")
    except Exception:
        pass

    seen = set()
    for c in candidates:
        if not c.is_dir():
            continue
        key = str(c.resolve())
        if key in seen:
            continue
        seen.add(key)
        if all((c / f"{cam}_mask.png").is_file() for cam in CAMS):
            return c.resolve()
    return None


def _load_masks(masks_dir, cams):
    if masks_dir is None:
        return {}
    result = {}
    for cam in CAMS:
        path = Path(masks_dir) / f"{cam}_mask.png"
        img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if img is None:
            raise FileNotFoundError(f"cannot read mask: {path}")
        # Masks are normally authored at the native 1920 resolution.  Scale
        # them to the capture resolution used for this run.
        if (img.shape[1], img.shape[0]) != (cams[cam].W, cams[cam].H):
            img = cv2.resize(
                img, (cams[cam].W, cams[cam].H), interpolation=cv2.INTER_NEAREST
            )
        result[cam] = img
    return result


def _scale_intrinsics(data, target_w, target_h):
    """Scale a Scaramuzza fisheye model to the requested resolution."""
    if target_w <= 0 or target_h <= 0:
        raise ValueError(f"invalid target resolution: {target_w}x{target_h}")
    src = data.get("resolution") or {}
    src_w = int(src.get("width", 0))
    src_h = int(src.get("height", 0))
    if src_w <= 0 or src_h <= 0:
        raise ValueError("intrinsic JSON has no valid resolution")

    sx = float(target_w) / float(src_w)
    sy = float(target_h) / float(src_h)
    if abs(sx - sy) > 1e-4 * max(abs(sx), abs(sy), 1.0):
        raise ValueError(
            f"aspect ratio mismatch: native {src_w}x{src_h} -> "
            f"target {target_w}x{target_h}"
        )

    scale = 0.5 * (sx + sy)
    out = json.loads(json.dumps(data))
    out["resolution"] = {"width": int(target_w), "height": int(target_h)}
    try:
        out["focal_length"]["fx"] = float(out["focal_length"]["fx"]) * scale
        out["focal_length"]["fy"] = float(out["focal_length"]["fy"]) * scale
        out["principal_point"]["cx"] = float(out["principal_point"]["cx"]) * scale
        out["principal_point"]["cy"] = float(out["principal_point"]["cy"]) * scale
    except KeyError as exc:
        raise ValueError(f"intrinsic JSON missing field: {exc}") from exc

    a = [float(x) for x in out["dist_coeffs"][0]]
    if len(a) < 5:
        raise ValueError("dist_coeffs must contain at least 5 coefficients")
    out["dist_coeffs"][0] = [
        a[0] * scale,
        a[1],
        a[2] / scale,
        a[3] / (scale ** 2),
        a[4] / (scale ** 3),
    ] + a[5:]
    return out, scale


def _load_canvas(path):
    if not path:
        return None
    data = _load_json(path)
    canvas = data.get("canvas")
    if not isinstance(canvas, dict):
        raise ValueError(f"no canvas object in {path}")
    return json.loads(json.dumps(canvas))


def _load_triplets(base, max_n):
    base = Path(base)
    fronts = sorted(base.glob("*_front.jpg"))
    if not fronts:
        raise FileNotFoundError(f"no *_front.jpg under {base}")
    if max_n <= 0:
        raise ValueError("--max must be positive")

    triplets = []
    for front in fronts:
        idx = front.name.split("_", 1)[0]
        paths = {cam: base / f"{idx}_{cam}.jpg" for cam in CAMS}
        missing = [str(p) for p in paths.values() if not p.is_file()]
        if missing:
            raise FileNotFoundError("incomplete triplet: " + ", ".join(missing))
        triplets.append({"idx": idx, "paths": paths})
        if len(triplets) >= max_n:
            break
    return triplets


def _jsonable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating, np.integer)):
        return float(value)
    if isinstance(value, dict):
        return {k: _jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(v) for v in value]
    return value


def rotation_angle_deg(rot_a, rot_b):
    """Geodesic angle between two rotation matrices in degrees."""
    rel = np.asarray(rot_a, dtype=np.float64) @ np.asarray(rot_b, dtype=np.float64).T
    c = float(np.clip((np.trace(rel) - 1.0) / 2.0, -1.0, 1.0))
    return math.degrees(math.acos(c))


def mean_rotation(rotations, weights=None):
    """Chordal L2 mean of rotations, projected back to SO(3)."""
    if not rotations:
        raise ValueError("cannot average empty rotation list")
    if weights is None:
        weights = np.ones(len(rotations), dtype=np.float64)
    m = np.zeros((3, 3), dtype=np.float64)
    for rot, weight in zip(rotations, weights):
        m += float(weight) * np.asarray(rot, dtype=np.float64)
    u, _, vt = np.linalg.svd(m)
    out = u @ vt
    if np.linalg.det(out) < 0.0:
        u[:, -1] *= -1.0
        out = u @ vt
    return out


def aggregate_pair_rotations(values, consensus_deg=1.5, min_consensus=3):
    """Robust multi-frame R aggregation.

    Pick a medoid seed, keep rotations within consensus_deg of the current
    weighted chordal mean, and iterate a few times.  This avoids letting one
    high-inlier frame or a single bad match cluster dominate the result.
    """
    rots = [np.asarray(v["R"], dtype=np.float64) for v in values]
    weights = np.array(
        [max(1.0, float(v["inliers"])) for v in values], dtype=np.float64
    )
    n = len(rots)
    if n == 0:
        raise ValueError("cannot aggregate empty pair estimates")
    if n == 1:
        mask = np.array([True])
        mean = rots[0]
    else:
        dist = np.zeros((n, n), dtype=np.float64)
        for i in range(n):
            for j in range(i + 1, n):
                d = rotation_angle_deg(rots[i], rots[j])
                dist[i, j] = d
                dist[j, i] = d
        # Weighted medoid seed: robust against a small cluster of outliers.
        seed = int(np.argmin(dist @ weights))
        mask = dist[seed] <= consensus_deg
        need = min(max(1, int(min_consensus)), n)
        if int(mask.sum()) < need:
            order = np.argsort(dist[seed])
            mask = np.zeros(n, dtype=bool)
            mask[order[:need]] = True
        mean = mean_rotation(
            [rots[i] for i in range(n) if mask[i]], weights[mask]
        )
        for _ in range(4):
            dd = np.array([rotation_angle_deg(r, mean) for r in rots])
            new_mask = dd <= consensus_deg
            if int(new_mask.sum()) < need:
                order = np.argsort(dd)
                new_mask = np.zeros(n, dtype=bool)
                new_mask[order[:need]] = True
            if np.array_equal(new_mask, mask):
                break
            mask = new_mask
            mean = mean_rotation(
                [rots[i] for i in range(n) if mask[i]], weights[mask]
            )

    dd = np.array([rotation_angle_deg(r, mean) for r in rots])
    selected = [values[i] for i in range(n) if mask[i]]
    sel_dd = dd[mask]
    return mean, {
        "n": n,
        "consensus_n": int(mask.sum()),
        "consensus_ratio": float(mask.sum() / n),
        "consensus_deg": float(consensus_deg),
        "consensus_std_deg": float(sel_dd.std()) if len(sel_dd) else 0.0,
        "consensus_max_deg": float(sel_dd.max()) if len(sel_dd) else 0.0,
        "inliers_mean": float(np.mean([v["inliers"] for v in selected])),
        "inliers_min": int(min(v["inliers"] for v in selected)),
        "inliers_median": float(np.median([v["inliers"] for v in selected])),
        "matches_mean": float(np.mean([v["matches"] for v in selected])),
        "rmse_deg": float(np.mean([v["rmse_deg"] for v in selected])),
        "selected_idxs": [v["idx"] for v in selected],
        "R": mean,
    }


def quality_check_pair(summary, min_inliers, min_consensus_ratio, max_std_deg):
    """Return (ok, reasons) for one aggregated camera pair."""
    reasons = []
    if float(summary["inliers_mean"]) < float(min_inliers):
        reasons.append(
            f"inliers_mean {summary['inliers_mean']:.1f} < {float(min_inliers):.1f}"
        )
    if float(summary["consensus_ratio"]) < float(min_consensus_ratio):
        reasons.append(
            f"consensus_ratio {summary['consensus_ratio']:.2f} < "
            f"{float(min_consensus_ratio):.2f}"
        )
    if float(summary["consensus_std_deg"]) > float(max_std_deg):
        reasons.append(
            f"consensus_std_deg {summary['consensus_std_deg']:.2f} > "
            f"{float(max_std_deg):.2f}"
        )
    return (len(reasons) == 0), reasons


def main():
    ap = argparse.ArgumentParser(
        description="Three-camera fisheye R/coverage self-calibration "
                    "using the driver package as the intrinsic source."
    )
    ap.add_argument("--triplets", required=True, help="directory with NNN_front.jpg etc.")
    ap.add_argument("--out", required=True, help="output directory")
    ap.add_argument("--name", default="selfcal", help="extrinsics output name")
    ap.add_argument("--driver-config", default="",
                    help="usv_vision_gmsl_cpp/config directory; auto-detected if omitted")
    ap.add_argument("--masks-dir", default="",
                    help="explicit camera exclusion masks directory; disabled by default")
    ap.add_argument("--no-masks", action="store_true",
                    help="do not use camera exclusion masks (default; kept for compatibility)")
    ap.add_argument("--canvas-from", default="",
                    help="existing extrinsics JSON whose canvas should be preserved")
    ap.add_argument("--pano-width", type=int, default=1280)
    ap.add_argument("--pano-height", type=int, default=1024)
    ap.add_argument("--max", type=int, default=12)
    ap.add_argument("--preview-idx", type=int, default=0)
    ap.add_argument("--no-preview", action="store_true")
    ap.add_argument("--f-a", type=float, default=300.0)
    ap.add_argument("--f-c", type=float, default=900.0)
    ap.add_argument("--pitch-min", type=float, default=-18.0)
    ap.add_argument("--pitch-max", type=float, default=26.0)
    ap.add_argument("--feather", type=float, default=8.0)
    ap.add_argument("--consensus-deg", type=float, default=1.5,
                    help="max rotation distance from consensus mean (default 1.5 deg)")
    ap.add_argument("--min-consensus", type=int, default=3,
                    help="minimum triplets in the consensus cluster (default 3)")
    ap.add_argument("--min-inliers", type=float, default=30.0,
                    help="minimum mean inliers per pair (default 30)")
    ap.add_argument("--min-consensus-ratio", type=float, default=0.5,
                    help="minimum fraction of triplets in consensus (default 0.5)")
    ap.add_argument("--max-consensus-std-deg", type=float, default=1.0,
                    help="maximum std of consensus rotation error (default 1.0 deg)")
    ap.add_argument("--allow-low-quality", action="store_true",
                    help="write draft outputs even when quality gates fail")
    args = ap.parse_args()

    out = Path(args.out).expanduser().resolve()
    out.mkdir(parents=True, exist_ok=True)
    triplets = _load_triplets(args.triplets, args.max)
    if not triplets:
        raise RuntimeError("no usable triplets")

    # Verify image size once, so self-cal and output scaling cannot disagree.
    sample = cv2.imread(str(triplets[0]["paths"]["front"]))
    if sample is None:
        raise RuntimeError(f"cannot read {triplets[0]['paths']['front']}")
    capture_h, capture_w = sample.shape[:2]
    for triplet in triplets:
        for cam in CAMS:
            img = cv2.imread(str(triplet["paths"][cam]))
            if img is None:
                raise RuntimeError(f"cannot read {triplet['paths'][cam]}")
            if img.shape[:2] != (capture_h, capture_w):
                raise RuntimeError(
                    f"resolution mismatch: {triplet['paths'][cam]} is "
                    f"{img.shape[1]}x{img.shape[0]}, expected {capture_w}x{capture_h}"
                )

    driver_config = _find_driver_config(args.driver_config)
    native = _load_driver_intrinsics(driver_config)
    print(f"driver config: {driver_config}")
    print(f"capture size: {capture_w}x{capture_h}, triplets={len(triplets)}")
    for cam in CAMS:
        n = native[cam]["data"]["resolution"]
        print(f"  {cam}: {native[cam]['path']} ({n['width']}x{n['height']})")

    capture_calib = {}
    capture_scales = {}
    for cam in CAMS:
        capture_calib[cam], capture_scales[cam] = _scale_intrinsics(
            native[cam]["data"], capture_w, capture_h
        )

    cams = {c: Fisheye(data=capture_calib[c]) for c in CAMS}
    # Calibration must not silently inherit runtime masks.  Masks are opt-in
    # only via an explicit --masks-dir (legacy runs used MASK = "").
    masks_dir = None
    if args.masks_dir and not args.no_masks:
        candidate = Path(args.masks_dir).expanduser()
        if not candidate.is_dir():
            raise FileNotFoundError(f"masks directory not found: {candidate}")
        masks_dir = candidate.resolve()
    masks = _load_masks(masks_dir, cams)
    if masks_dir is not None:
        print(f"masks: {masks_dir}")
    else:
        print("masks: none")
    maps = {
        c: make_angle_maps(cams[c], "", f_a=args.f_a, mask_img=masks.get(c))
        for c in CAMS
    }
    sift = cv2.SIFT_create(nfeatures=4000, contrastThreshold=0.01, edgeThreshold=12)

    per_pair = {"front-left": [], "front-right": []}
    best = {}
    for ti, triplet in enumerate(triplets):
        idx = triplet["idx"]
        imgs = {c: cv2.imread(str(triplet["paths"][c])) for c in CAMS}
        if any(v is None for v in imgs.values()):
            continue

        a_imgs, grays, kps, dess = {}, {}, {}, {}
        for c in CAMS:
            a_imgs[c], grays[c] = angle_image(imgs[c], maps[c])
            kps[c], dess[c] = sift.detectAndCompute(
                grays[c], maps[c]["valid"] * 255
            )

        for pair, side in (("front-left", "left"), ("front-right", "right")):
            good = match_pair(dess["front"], dess[side])
            if len(good) < 12:
                print(f"{idx} {pair}: matches={len(good)} (too few)")
                continue
            bf = kp_bearings([kps["front"][m.queryIdx] for m in good], maps["front"])
            bs = kp_bearings([kps[side][m.trainIdx] for m in good], maps[side])
            est = estimate_rot(bs, bf, thr_deg=0.6, iters=6000, seed=ti)
            if est is None:
                continue
            y, p, r = rot_to_ypr(est["R"])
            est.update({
                "idx": idx,
                "yaw": y,
                "pitch": p,
                "roll": r,
                "pair": pair,
            })
            per_pair[pair].append(est)
            print(
                f"{idx} {pair}: matches={est['matches']} inliers={est['inliers']} "
                f"rmse={est['rmse_deg']:.3f}deg yaw={y:.2f} "
                f"pitch={p:.2f} roll={r:.2f}"
            )
            if pair not in best or est["inliers"] > best[pair]["inliers"]:
                best[pair] = est

    for pair in ("front-left", "front-right"):
        if not per_pair[pair]:
            raise RuntimeError(f"calibration failed: missing {pair} estimates")

    stats = {}
    for pair, values in per_pair.items():
        if not values:
            continue
        arr = np.array([
            [e["yaw"], e["pitch"], e["roll"], e["inliers"], e["rmse_deg"]]
            for e in values
        ])
        stats[pair] = {
            "n": len(values),
            "yaw_mean": float(arr[:, 0].mean()),
            "yaw_std": float(arr[:, 0].std()),
            "pitch_mean": float(arr[:, 1].mean()),
            "pitch_std": float(arr[:, 1].std()),
            "roll_mean": float(arr[:, 2].mean()),
            "roll_std": float(arr[:, 2].std()),
            "inliers_mean": float(arr[:, 3].mean()),
            "rmse_mean": float(arr[:, 4].mean()),
        }

    aggregates = {}
    quality_pairs = {}
    for pair in ("front-left", "front-right"):
        mean_R, agg = aggregate_pair_rotations(
            per_pair[pair],
            consensus_deg=args.consensus_deg,
            min_consensus=args.min_consensus,
        )
        y, p, r = rot_to_ypr(mean_R)
        agg.update({"yaw": y, "pitch": p, "roll": r, "pair": pair})
        ok, reasons = quality_check_pair(
            agg, args.min_inliers, args.min_consensus_ratio,
            args.max_consensus_std_deg,
        )
        quality_pairs[pair] = {"ok": ok, "reasons": reasons}
        aggregates[pair] = agg
        print(
            f"{pair}: aggregate yaw={y:.2f} pitch={p:.2f} roll={r:.2f}, "
            f"consensus={agg['consensus_n']}/{agg['n']} "
            f"inliers_mean={agg['inliers_mean']:.1f} "
            f"std={agg['consensus_std_deg']:.3f}deg "
            f"quality={'OK' if ok else 'FAIL'}"
        )
        if reasons:
            print(f"  quality: {'; '.join(reasons)}")

    quality = {
        "ok": all(v["ok"] for v in quality_pairs.values()),
        "pairs": quality_pairs,
        "thresholds": {
            "min_inliers": float(args.min_inliers),
            "min_consensus_ratio": float(args.min_consensus_ratio),
            "max_consensus_std_deg": float(args.max_consensus_std_deg),
            "consensus_deg": float(args.consensus_deg),
            "min_consensus": int(args.min_consensus),
        },
    }

    if not quality["ok"] and not args.allow_low_quality:
        failure = {
            "capture": {
                "triplets": str(Path(args.triplets).expanduser().resolve()),
                "count": len(triplets),
                "width": capture_w,
                "height": capture_h,
            },
            "driver_config": str(driver_config),
            "masks_dir": str(masks_dir) if masks_dir is not None else "",
            "best": {
                k: {kk: _jsonable(vv) for kk, vv in v.items() if kk != "inl"}
                for k, v in best.items()
            },
            "aggregate": _jsonable(aggregates),
            "stats": stats,
            "quality": quality,
            "error": "quality gate failed; no extrinsics/calib written",
        }
        _write_json(out / "calib_report.json", failure)
        fail_lines = [
            "# Three-camera panorama self-calibration report",
            "",
            f"- Triple dir: `{failure['capture']['triplets']}`",
            f"- Capture: {capture_w}x{capture_h}, {len(triplets)} triplet(s)",
            f"- Masks: `{masks_dir if masks_dir is not None else 'none'}`",
            "- Quality gate: **FAIL** (no extrinsics/calib written)",
            "",
            "## Quality reasons",
        ]
        for pair, item in quality_pairs.items():
            fail_lines.append(
                f"- **{pair}**: ok={item['ok']}, reasons={item['reasons'] or 'none'}"
            )
        fail_lines.extend(["", "## Robust multi-frame rotation (camera -> front)"])
        for pair in ("front-left", "front-right"):
            agg = aggregates[pair]
            fail_lines.append(
                f"- **{pair}**: consensus={agg['consensus_n']}/{agg['n']}, "
                f"yaw={agg['yaw']:.2f}°, pitch={agg['pitch']:.2f}°, "
                f"roll={agg['roll']:.2f}°, inliers_mean={agg['inliers_mean']:.1f}, "
                f"std={agg['consensus_std_deg']:.3f}°"
            )
        with open(out / "report.md", "w", encoding="utf-8") as f:
            f.write("\n".join(fail_lines) + "\n")
        reasons_text = "; ".join(
            f"{pair}: {', '.join(item['reasons']) if item['reasons'] else 'ok'}"
            for pair, item in quality_pairs.items()
        )
        raise RuntimeError(f"quality gate failed (use --allow-low-quality for draft): {reasons_text}")

    Rmap = {
        "front": np.eye(3),
        "left": aggregates["front-left"]["R"],
        "right": aggregates["front-right"]["R"],
    }
    ranges = {}
    for cam in CAMS:
        h = horizon_range(cams[cam], Rmap[cam], maps[cam], margin_px=8)
        if h is None:
            raise RuntimeError(f"no usable horizon coverage for {cam}")
        ranges[cam] = h
        print(
            f"{cam}: horizon [{h['yaw_min']:.2f},{h['yaw_max']:.2f}] "
            f"pitch [{h['pitch_min']:.2f},{h['pitch_max']:.2f}]"
        )

    order = sorted(ranges.items(), key=lambda kv: kv[1]["yaw_min"])
    overlaps = {}
    for (ca, ha), (cb, hb) in zip(order, order[1:]):
        overlaps[f"{ca}-{cb}"] = round(
            min(ha["yaw_max"], hb["yaw_max"]) - max(ha["yaw_min"], hb["yaw_min"]),
            2,
        )

    def recommend(target, min_overlap=15.0):
        half = target / 2.0
        left_need = max(0.0, half - abs(ranges["left"]["yaw_min"]))
        right_need = max(0.0, half - ranges["right"]["yaw_max"])
        return {
            "target_deg": target,
            "left_outward_deg": round(left_need, 2),
            "right_outward_deg": round(right_need, 2),
            "left_overlap_after_deg": round(
                overlaps.get("left-front", 0.0) - left_need, 2
            ),
            "right_overlap_after_deg": round(
                overlaps.get("front-right", 0.0) - right_need, 2
            ),
            "min_overlap_deg": min_overlap,
            "feasible": bool(
                overlaps.get("left-front", 0.0) - left_need >= min_overlap
                and overlaps.get("front-right", 0.0) - right_need >= min_overlap
            ),
        }

    recommendations = {"225": recommend(225), "240": recommend(240)}
    canvas = _load_canvas(args.canvas_from)
    if canvas is None:
        canvas = {
            "f_c": args.f_c,
            "yaw_min_deg": min(h["yaw_min"] for h in ranges.values()) - 1.0,
            "yaw_max_deg": max(h["yaw_max"] for h in ranges.values()) + 1.0,
            "pitch_min_deg": args.pitch_min,
            "pitch_max_deg": args.pitch_max,
            "feather_deg": args.feather,
        }
    else:
        canvas.setdefault("f_c", args.f_c)
        canvas.setdefault("yaw_min_deg",
                          min(h["yaw_min"] for h in ranges.values()) - 1.0)
        canvas.setdefault("yaw_max_deg",
                          max(h["yaw_max"] for h in ranges.values()) + 1.0)
        canvas.setdefault("pitch_min_deg", args.pitch_min)
        canvas.setdefault("pitch_max_deg", args.pitch_max)
        canvas.setdefault("feather_deg", args.feather)

    # Generate pano intrinsics from the same native source, never from the
    # already-scaled capture copy.
    pano_w = int(args.pano_width)
    pano_h = int(args.pano_height)
    calib_dirname = (
        f"calib_{pano_w}" if pano_w == 1280 else f"calib_{pano_w}x{pano_h}"
    )
    calib_dir = out / calib_dirname
    pano_scales = {}
    pano_files = {}
    for cam in CAMS:
        scaled, pano_scales[cam] = _scale_intrinsics(
            native[cam]["data"], pano_w, pano_h
        )
        filename = f"{cam}_{pano_w}x{pano_h}.json"
        _write_json(calib_dir / filename, scaled)
        pano_files[cam] = f"{calib_dirname}/{filename}"

    extrinsics = {
        "canvas": canvas,
        "cameras": {
            cam: {
                "intrinsic": pano_files[cam],
                "R": Rmap[cam].tolist(),
            }
            for cam in CAMS
        },
        "source": (
            f"offline self-cal, driver intrinsics, capture "
            f"{capture_w}x{capture_h}, pano {pano_w}x{pano_h}"
            + ("" if quality["ok"] else ", LOW-QUALITY DRAFT (quality gate bypassed)")
        ),
    }
    extrinsics_path = out / f"panorama_extrinsics_{args.name}.json"
    _write_json(extrinsics_path, extrinsics)

    report = {
        "capture": {
            "triplets": str(Path(args.triplets).expanduser().resolve()),
            "count": len(triplets),
            "width": capture_w,
            "height": capture_h,
        },
        "driver_config": str(driver_config),
        "masks_dir": str(masks_dir) if masks_dir is not None else "",
        "best": {
            k: {kk: _jsonable(vv) for kk, vv in v.items() if kk != "inl"}
            for k, v in best.items()
        },
        "aggregate": _jsonable(aggregates),
        "quality": quality,
        "stats": stats,
        "ranges": ranges,
        "overlaps_deg": overlaps,
        "recommendations": recommendations,
        "canvas": canvas,
    }
    _write_json(out / "calib_report.json", report)

    lines = [
        "# Three-camera panorama self-calibration report",
        "",
        f"- Triple dir: `{report['capture']['triplets']}`",
        f"- Capture: {capture_w}x{capture_h}, {len(triplets)} triplet(s)",
        f"- Driver config: `{driver_config}`",
        f"- Masks: `{masks_dir if masks_dir is not None else 'none'}`",
        f"- Quality gate: `{'PASS' if quality['ok'] else 'FAIL (draft allowed by --allow-low-quality)'}`",
        f"- Aggregation: `consensus <= {args.consensus_deg:.2f}°`, "
        f"`min_inliers {args.min_inliers:.0f}`, "
        f"`min_consensus_ratio {args.min_consensus_ratio:.2f}`, "
        f"`max_std {args.max_consensus_std_deg:.2f}°`",
        f"- Pano intrinsics: `{calib_dirname}` ({pano_w}x{pano_h})",
        "",
        "## Robust multi-frame rotation (camera -> front)",
    ]
    for pair in ("front-left", "front-right"):
        agg = aggregates[pair]
        lines.append(
            f"- **{pair}**: consensus={agg['consensus_n']}/{agg['n']} "
            f"({agg['consensus_ratio'] * 100:.0f}%), "
            f"yaw={agg['yaw']:.2f}°, pitch={agg['pitch']:.2f}°, roll={agg['roll']:.2f}°, "
            f"inliers_mean={agg['inliers_mean']:.1f}, rmse={agg['rmse_deg']:.3f}°, "
            f"std={agg['consensus_std_deg']:.3f}°, max_dev={agg['consensus_max_deg']:.3f}°"
        )
    lines.extend(["", "## Quality gate"])
    for pair, item in quality_pairs.items():
        lines.append(
            f"- **{pair}**: `{'PASS' if item['ok'] else 'FAIL'}`"
            + (f" ({'; '.join(item['reasons'])})" if item["reasons"] else "")
        )
    lines.extend(["", "## Pairwise rotation statistics (all triplets, diagnostics)"])
    for pair, st in stats.items():
        lines.append(
            f"- **{pair}**: n={st['n']}, "
            f"yaw={st['yaw_mean']:.2f}±{st['yaw_std']:.2f}°, "
            f"pitch={st['pitch_mean']:.2f}±{st['pitch_std']:.2f}°, "
            f"roll={st['roll_mean']:.2f}±{st['roll_std']:.2f}°, "
            f"inliers={st['inliers_mean']:.0f}, rmse={st['rmse_mean']:.3f}°"
        )
    lines.extend(["", "## Horizon coverage (usable, margin eroded)"])
    for cam, h in ranges.items():
        lines.append(
            f"- **{cam}**: yaw [{h['yaw_min']:.2f}, {h['yaw_max']:.2f}]°, "
            f"pitch [{h['pitch_min']:.2f}, {h['pitch_max']:.2f}]°"
        )
    lines.extend([
        "",
        f"- Continuous coverage: "
        f"**{min(h['yaw_min'] for h in ranges.values()):.2f} .. "
        f"{max(h['yaw_max'] for h in ranges.values()):.2f}°**",
        f"- Overlaps: {overlaps}",
        "",
        "## Mount adjustment for target coverage",
    ])
    for k, r in recommendations.items():
        lines.append(
            f"- **{k}°**: left +{r['left_outward_deg']:.2f}°, "
            f"right +{r['right_outward_deg']:.2f}°; "
            f"overlap after = {r['left_overlap_after_deg']:.2f}° / "
            f"{r['right_overlap_after_deg']:.2f}°; feasible={r['feasible']}"
        )
    lines.extend(["", "## Intrinsic scaling", ""])
    for cam in CAMS:
        lines.append(
            f"- **{cam}**: native {native[cam]['data']['resolution']['width']}x"
            f"{native[cam]['data']['resolution']['height']} → "
            f"capture {capture_w}x{capture_h} (s={capture_scales[cam]:.6f}), "
            f"pano {pano_w}x{pano_h} (s={pano_scales[cam]:.6f})"
        )
    with open(out / "report.md", "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    meta = {
        "tool": "usv_panorama/tools/selfcal/panorama_selfcal.py",
        "triplets": str(Path(args.triplets).expanduser().resolve()),
        "triplet_count": len(triplets),
        "capture": {"width": capture_w, "height": capture_h},
        "driver_config": str(driver_config),
        "masks_dir": str(masks_dir) if masks_dir is not None else "",
        "aggregation": {
            pair: {
                k: _jsonable(v) for k, v in agg.items() if k != "R"
            }
            for pair, agg in aggregates.items()
        },
        "quality": quality,
        "intrinsics": {
            cam: {
                "yaml": native[cam]["yaml"],
                "path": native[cam]["path"],
                "sha256": _sha256(native[cam]["path"]),
                "native_width": native[cam]["data"]["resolution"]["width"],
                "native_height": native[cam]["data"]["resolution"]["height"],
                "capture_scale": capture_scales[cam],
                "pano_scale": pano_scales[cam],
            }
            for cam in CAMS
        },
        "pano": {
            "width": pano_w,
            "height": pano_h,
            "calib_dir": calib_dirname,
            "extrinsics": str(extrinsics_path),
        },
        "canvas": canvas,
        "R": {cam: Rmap[cam].tolist() for cam in CAMS},
        "coverage": ranges,
    }
    _write_json(out / "selfcal_meta.json", meta)

    if not args.no_preview:
        if args.preview_idx < 0 or args.preview_idx >= len(triplets):
            raise ValueError("--preview-idx out of range")
        triplet = triplets[args.preview_idx]
        imgs = {c: cv2.imread(str(triplet["paths"][c])) for c in CAMS}
        stitch(
            imgs, cams, maps, Rmap, ranges, triplet["idx"],
            str(out / "panorama_selfcal.jpg"),
            f_c=float(canvas.get("f_c", args.f_c)),
            pitch_min=float(canvas.get("pitch_min_deg", args.pitch_min)),
            pitch_max=float(canvas.get("pitch_max_deg", args.pitch_max)),
            feather=float(canvas.get("feather_deg", args.feather)),
        )

    print(f"wrote {extrinsics_path}")
    print(f"wrote {out / 'calib_report.json'}")
    print(f"wrote {out / 'report.md'}")
    print(f"wrote {out / 'selfcal_meta.json'}")
    print(f"pano intrinsics: {calib_dir}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
