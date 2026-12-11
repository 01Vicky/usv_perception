#!/usr/bin/env bash
# preflight_check.sh —— 上板起链路之前的"配置对不上"自检（只读）
#
# 专治换板：同一型号另一块板，/dev/videoN 枚举、标定文件、蒙板、engine 都可能不一样。
# 起栈前跑一次，逐项 PASS/FAIL 并给出**具体修改命令**。
#
# 用法（在工作区根目录，且已 source 过 ROS）：
#   cd <ws> && source /opt/ros/humble/setup.bash && source install/setup.bash
#   bash src/usv_perception/usv_vision/scripts/preflight_check.sh
#   CAMERAS=front,right,left bash ...      # 只查这几路（默认三路）
#
# 退出码：0 全通过；1 有 FAIL
set -uo pipefail

PKG="src/usv_perception"
CAM_LIST="${CAMERAS:-front,right,left}"
FAIL=0
WARN=0

ok()   { printf '  [OK]   %s\n' "$*"; }
bad()  { printf '  [FAIL] %s\n' "$*"; FAIL=$((FAIL+1)); }
warn() { printf '  [WARN] %s\n' "$*"; WARN=$((WARN+1)); }
hint() { printf '         → %s\n' "$*"; }
sec()  { printf '\n── %s ──\n' "$*"; }

# yaml_get <file> <key>：取 /**/ros__parameters 下的字段
yaml_get() {
  python3 - "$1" "$2" 2>/dev/null <<'PYEOF'
import sys, yaml
path, key = sys.argv[1], sys.argv[2]
d = yaml.safe_load(open(path, encoding="utf-8")) or {}
p = d.get("/**", {}).get("ros__parameters", d) or {}
v = p.get(key, "")
if isinstance(v, bool):
    v = "1" if v else "0"
print(v)
PYEOF
}

# 依次在 cwd 逐级向上 / 包源码树 / install share 里找文件
find_file() {
  local rel="$1" cur up cand i
  [[ -z "${rel}" ]] && return 1
  [[ -f "${rel}" ]] && { echo "${rel}"; return 0; }
  cur="$PWD"
  for i in 1 2 3 4 5 6; do
    if [[ -f "${cur}/${rel}" ]]; then echo "${cur}/${rel}"; return 0; fi
    up="$(dirname "${cur}")"; [[ "${up}" = "${cur}" ]] && break; cur="${up}"
  done
  # 两个包都要找：配置/标定在 gmsl_cpp，mask 在 usv_vision
  for pkg in usv_vision usv_vision_gmsl_cpp; do
    for cand in "${PKG}/${pkg}/${rel}" "install/${pkg}/share/${pkg}/${rel}"; do
      [[ -f "${cand}" ]] && { echo "${cand}"; return 0; }
    done
  done
  # 兜底：install 下任意 share 目录里同名相对路径
  for cand in install/*/share/*/"${rel}"; do
    [[ -f "${cand}" ]] && { echo "${cand}"; return 0; }
  done
  return 1
}

printf 'preflight_check  目录=%s  相机=%s\n' "$(pwd)" "${CAM_LIST}"

# ── 1. 布局与环境 ───────────────────────────────────────────
sec "1. 工作区布局 / ROS"
if [[ -d "${PKG}/usv_vision" && -d "${PKG}/usv_vision_gmsl_cpp" ]]; then
  ok "布局正确：${PKG}/{usv_vision,usv_vision_gmsl_cpp}"
else
  bad "找不到 ${PKG}/ 下的两个包"
  hint "把交付包的 usv_perception/ 拷到 <ws>/src/ 下，并在 <ws> 根目录运行本脚本"
fi

if command -v ros2 >/dev/null 2>&1; then
  ok "ros2 可用"
  if ros2 pkg list 2>/dev/null | grep -qx "usv_vision"; then
    ok "usv_vision 已编译（ros2 能看到）"
  else
    bad "ros2 看不到 usv_vision：还没 colcon build 或没 source install/setup.bash"
    hint "colcon build --packages-select usv_vision_gmsl_cpp usv_vision --symlink-install && source install/setup.bash"
  fi
else
  bad "ros2 不可用"
  hint "source /opt/ros/humble/setup.bash"
fi

# ── 2. 每路相机：device_path / 标定 / 本路蒙板 ──────────────
YI="${PKG}/usv_vision/config/yolo_infer.yaml"
YI_MASK_ON="$(yaml_get "${YI}" enable_mask)"
YI_MASK_TPL="$(yaml_get "${YI}" mask_path)"

IFS=',' read -r -a CAMS <<<"${CAM_LIST}"
for cam in "${CAMS[@]}"; do
  cam="$(echo "${cam}" | tr -d ' ')"
  yml="${PKG}/usv_vision_gmsl_cpp/config/gmsl_camera_cpp_${cam}.yaml"
  sec "2.${cam} 配置：$(basename "${yml}")"
  if [[ ! -f "${yml}" ]]; then
    bad "缺配置 ${yml}"
    hint "cp ${PKG}/usv_vision_gmsl_cpp/config/gmsl_camera_template.yaml ${yml}"
    continue
  fi

  dev="$(yaml_get "${yml}" device_path)"
  calib="$(yaml_get "${yml}" camera_info_url)"

  if [[ -z "${dev}" ]]; then
    bad "device_path 为空"
  elif [[ -e "${dev}" ]]; then
    ok "device_path=${dev} 存在（sysfs: $(cat "/sys/class/video4linux/$(basename "${dev}")/name" 2>/dev/null || echo '?')）"
  else
    bad "device_path=${dev} 在本机不存在（换板后 /dev/videoN 枚举变了）"
    hint "bash ${PKG}/usv_vision/scripts/board_bringup_probe.sh 看第 4 节相机列表，再改 ${yml}"
  fi

  if [[ -z "${calib}" ]]; then
    warn "camera_info_url 为空 → camera_info 的 K 全零，角度/内参不可用"
  elif cfile="$(find_file "${calib}")"; then
    ser="$(basename "${calib}" | cut -d_ -f2 | cut -d. -f1)"
    ok "标定文件在：${calib}（绑定相机序列号 ${ser}，换相机必须重标定）"
  else
    bad "标定文件找不到：${calib}"
    hint "确认 install 后有 share/usv_vision_gmsl_cpp/${calib}"
  fi

  if [[ "${YI_MASK_ON}" = "1" ]]; then
    local_mask="${YI_MASK_TPL//\{sensor\}/${cam}}"
    if mask_file="$(find_file "${local_mask}")"; then
      other=""
      base="$(basename "${mask_file}")"
      for known in front right left rear side; do
        if [[ ( "${base}" = "${known}_mask.png" || "${base}" = "${known}.png" ) && "${known}" != "${cam}" ]]; then
          other="${known}"
        fi
      done
      if [[ -n "${other}" ]]; then
        bad "本路(${cam})配置指向了 ${other} 的蒙板：${base}（节点会拒绝跨路使用）"
        hint "改名 ${cam}_mask.png，或把 mask_path 改成 config/masks/{sensor}_mask.png"
      else
        ok "本路蒙板在：${mask_file}"
      fi
    else
      bad "enable_mask=true 但本路(${cam})没有蒙板：${local_mask}"
      hint "补 ${PKG}/usv_vision/config/masks/${cam}_mask.png（make_masks.py 可生成模板），或先 enable_mask: false"
    fi
  fi
done

# ── 3. 识别侧：engine / reference 分辨率 ────────────────────
sec "3. 识别配置 yolo_infer.yaml"
eng="$(yaml_get "${YI}" engine_path)"
if [[ -n "${eng}" && -f "${eng}" ]]; then
  ok "engine 在：${eng}（$(du -h "${eng}" | cut -f1)）"
else
  bad "engine 不存在：${eng:-（未配置）}"
  hint "换板必须重导：python3 ${PKG}/usv_vision/scripts/export_engine_jetson.py --model model/yolo11n.pt --out ${eng:-model/jetson/yolo11n_fp16_640.engine}"
fi

refw="$(yaml_get "${YI}" reference_width)"
refh="$(yaml_get "${YI}" reference_height)"
printf '         reference_width/height = %s/%s（必须与相机原生分辨率一致，否则 bbox 坐标整体缩放错）\n' "${refw}" "${refh}"

# ── 4. 运行期依赖 ───────────────────────────────────────────
sec "4. 依赖与硬件能力"
python3 - <<'PYEOF' 2>/dev/null
mods = [("torch", True), ("tensorrt", True), ("cv2", True), ("numpy", True), ("ultralytics", False)]
for m, need in mods:
    try:
        mod = __import__(m)
        v = getattr(mod, "__version__", "?")
        extra = f" cuda_available={mod.cuda.is_available()}" if m == "torch" else ""
        print(f"  [OK]   {m}={v}{extra}")
    except Exception:
        print(f"  [{'FAIL' if need else 'WARN'}] {m} 缺失")
PYEOF
if [[ -f /opt/miivii/include/MvGmslCamera.h ]]; then
  ok "Miivii SDK 在位"
else
  bad "Miivii SDK 缺失（C++ 采集节点不会编译）"
fi

# ── 5. 结论 ─────────────────────────────────────────────────
sec "结论"
printf '  FAIL=%d  WARN=%d\n' "${FAIL}" "${WARN}"
if [[ ${FAIL} -eq 0 ]]; then
  echo "  配置与这块板对得上，可以起栈："
  echo "  ros2 launch usv_vision jetson_gmsl_full.launch.py \"cameras:=['${CAM_LIST//,/\',\'}']\""
  exit 0
fi
echo "  有 ${FAIL} 项硬伤，照上面的 → 逐条改完再跑本脚本，直到 FAIL=0。"
exit 1
