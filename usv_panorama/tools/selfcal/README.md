# Panorama self-calibration (R / coverage)

This tool estimates the relative rotations `R` of the three fisheye cameras and
reports the horizon coverage/overlap.  It uses the driver package as the single
source of native intrinsics:

```text
usv_vision_gmsl_cpp/config/gmsl_camera_cpp_{front,left,right}.yaml
  → camera_info_url
  → usv_vision_gmsl_cpp/config/calib/*.json
```

It does **not** modify the driver calibration, start cameras, change mediamtx,
or overwrite `profiles/`.

## Quick start

The camera launch must already be running, and the ROS workspace must be
sourced.  Then:

```bash
./usv_panorama/tools/selfcal/run_selfcal.sh /path/to/new/output
```

The script:

1. checks the front/left/right `image_raw` topics and publishers;
2. captures 12 synchronized triplets;
3. reads the native driver intrinsics;
4. scales them to the captured image size and estimates `R`;
5. generates 1280×1024 intrinsics for the panorama input;
6. writes a reviewable draft under the output directory.

If the camera is not publishing, the script stops with an error.  It never
starts the camera launch automatically.

## Why 1920 intrinsics are converted to 1280

The driver normally publishes 1920×1536 `image_raw` and 1280×1024
`image_pano`.  The native calibration is 1920×1536.  The self-cal tool uses
the captured size for `R` estimation and generates a separate 1280×1024 copy
for the panorama runtime.

Both copies are computed directly from the native calibration:

```text
native 1920×1536
  ├─ s_capture = capture_width / 1920   → self-calibration
  └─ s_pano    = 1280 / 1920            → calib_1280 for pano
```

No second scaling from the 1280 copy is performed.

Scaling of the Scaramuzza model:

```text
fx, fy, cx, cy *= s
a0 *= s
a1 unchanged
a2 /= s
a3 /= s²
a4 /= s³
```

The aspect ratio must match; a mismatch is a hard error.

## Output

```text
<out>/
  triplets/
    000_front.jpg
    000_left.jpg
    000_right.jpg
    ...
    meta.json
  capture_meta.json
  calib_1280/
    front_1280x1024.json
    left_1280x1024.json
    right_1280x1024.json
  panorama_extrinsics_selfcal.json
  calib_report.json
  report.md
  selfcal_meta.json
  panorama_selfcal.jpg
```

`panorama_extrinsics_selfcal.json` references `calib_1280/...` relative to
itself.  `selfcal_meta.json` records the driver YAML/intrinsic paths, hashes,
native/capture/pano resolutions and scale factors.

The output is a draft.  Review it, then copy the extrinsics JSON and
`calib_1280/` together into a profile if you want to deploy it.

## Masks

The runtime camera masks at `usv_vision/config/masks/{front,left,right}_mask.png`
are used automatically when all three exist.  The masks are scaled to the
capture resolution.  This is important for the real-boat result because the
masks suppress non-overlap/occluded image regions.

Disable them for a run with:

```bash
SELF_CAL_NO_MASKS=1 ./usv_panorama/tools/selfcal/run_selfcal.sh /path/to/out
```

or pass `--no-masks` to `panorama_selfcal.py`.

## Offline use / regression

Use existing triplets and skip ROS/camera checks:

```bash
SELF_CAL_TRIPLETS=/path/to/triplets \
SELF_CAL_NAME=offline_test \
./usv_panorama/tools/selfcal/run_selfcal.sh /path/to/new/output
```

For an indoor profile, point the canvas template at the indoor profile:

```bash
SELF_CAL_PROFILE=profiles/indoor_1280_full \
SELF_CAL_NO_MASKS=1 \
SELF_CAL_TRIPLETS=/path/to/indoor/triplets \
./usv_panorama/tools/selfcal/run_selfcal.sh /path/to/new/output
```

The default profile is `profiles/realboat_m8_20261211`.  Its canvas (including
the current pitch range and feather) is reused; only `R` and intrinsic paths
are replaced.  `seam_right_bias_deg` remains a runtime YAML parameter and is
not touched by this tool.

## Dependencies

ROS 2 Humble provides `rclpy` and `sensor_msgs`; install the Python packages
with:

```bash
python3 -m pip install -r usv_panorama/tools/selfcal/requirements.txt
```

The offline calibration needs `numpy`, `opencv-python` and `PyYAML`.

## Parameters

`panorama_selfcal.py` can also be used directly:

```bash
python3 usv_panorama/tools/selfcal/panorama_selfcal.py \
  --triplets /data/triplets \
  --out /data/out \
  --driver-config usv_vision_gmsl_cpp/config \
  --canvas-from profiles/realboat_m8_20261211/panorama_extrinsics_boat_1280_full.json \
  --pano-width 1280 --pano-height 1024 \
  --max 12
```

Use `--help` for all options.  Normal use should go through
`run_selfcal.sh`, which exposes only the output directory.

## Failure modes

- `ros2` missing: source the ROS/workspace environment first.
- missing camera topic/publisher: start the existing camera launch first; the
  tool does not start it.
- fewer than N synchronized triplets: capture fails; partial files are kept for
  inspection but self-calibration is not run.
- aspect ratio mismatch between a driver intrinsic and the capture resolution:
  hard error.
- fewer than 12 SIFT matches for a pair: calibration fails; capture a more
  textured/static scene.

## Scope

Only `R` and coverage are estimated.  Intrinsics are not optimized.  The pano
runtime uses the generated 1280 intrinsics; there is no runtime C++ scaling.
