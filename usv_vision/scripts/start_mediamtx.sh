#!/usr/bin/env bash
# start_mediamtx.sh —— 起本地 RTSP 服务器（采集节点的内置推流推到这里，8788/8554）
#
# 推流链路：C++ 采集节点 → H.264 → rtp → rtsp://127.0.0.1:8554/camN
#                       ↑ 需要 mediamtx 在跑，否则推流端连不上（识别不受影响）
#
# 用法：
#   bash start_mediamtx.sh                 # 用 ./mediamtx + ./mediamtx.yml（当前目录）
#   MTX_BIN=/home/nvidia/mediamtx MTX_CFG=/home/nvidia/mediamtx.yml bash start_mediamtx.sh
#   bash start_mediamtx.sh status|stop
set -uo pipefail

MTX_BIN="${MTX_BIN:-$(pwd)/mediamtx}"
MTX_CFG="${MTX_CFG:-$(pwd)/mediamtx.yml}"
LOG="${MTX_LOG:-$(pwd)/mediamtx.log}"
ACTION="${1:-start}"

running_pid() { pgrep -x mediamtx 2>/dev/null | head -1; }

case "${ACTION}" in
  status)
    pid="$(running_pid)"
    if [[ -n "${pid}" ]]; then
      echo "mediamtx 在跑 pid=${pid}"
      ss -lntp 2>/dev/null | grep -E ":(8554|1935|8888) " || true
      exit 0
    fi
    echo "mediamtx 没在跑"; exit 1
    ;;
  stop)
    pkill -x mediamtx 2>/dev/null && echo "已停止" || echo "本来就没跑"
    exit 0
    ;;
  start) ;;
  *) echo "用法: $0 [start|status|stop]" >&2; exit 2 ;;
esac

if [[ -z "$(running_pid)" ]]; then
  [[ -x "${MTX_BIN}" ]] || { echo "找不到可执行文件：${MTX_BIN}（用 MTX_BIN= 指定）" >&2; exit 3; }
  [[ -f "${MTX_CFG}" ]] || { echo "找不到配置：${MTX_CFG}（用 MTX_CFG= 指定）" >&2; exit 3; }
  cd "$(dirname "${MTX_CFG}")" || exit 3
  nohup "${MTX_BIN}" "${MTX_CFG}" >"${LOG}" 2>&1 &
  sleep 2
  echo "已启动 mediamtx（日志 ${LOG}）"
else
  echo "mediamtx 已在运行（pid=$(running_pid)），不重复启动"
fi

for p in 8554 1935 8888; do
  if ss -lnt 2>/dev/null | grep -q ":${p} "; then echo "  [OK]   端口 ${p} 在听"
  else echo "  [FAIL] 端口 ${p} 没起来，看 ${LOG}"; exit 1; fi
done
echo
echo "推流/拉流自检："
echo "  ffprobe -v error -show_entries stream=codec_name,width,height -of csv rtsp://127.0.0.1:8554/cam1"
echo "  ffplay  rtsp://127.0.0.1:8554/cam1     # 或 VLC 打开同地址"
echo "注意：cam1/cam2/cam3 由 launch 按 cameras 顺序注入（front→cam1、right→cam2、left→cam3）。"
