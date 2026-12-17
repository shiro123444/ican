#!/usr/bin/env bash
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ ! -f "$DIR/lichtblick/index.html" ]]; then
  echo "找不到 $DIR/lichtblick/index.html"
  echo "这是从 ghcr.io/lichtblick-suite/lichtblick 抽出来的静态包，不入库。"
  exit 1
fi
echo ""
echo "  Lichtblick（浏览器版 RViz）  http://127.0.0.1:8080"
echo "  连接：Open connection -> Rosbridge (ROS 2) -> ws://<车IP>:9090"
echo "  按 Ctrl+C 停止服务。"
echo ""
(
  sleep 1
  if [[ "$(uname -s)" == "Darwin" ]] && command -v open >/dev/null 2>&1; then
    open "http://127.0.0.1:8080/" >/dev/null 2>&1 || true
  elif [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] && command -v xdg-open >/dev/null 2>&1; then
    xdg-open "http://127.0.0.1:8080/" >/dev/null 2>&1 || true
  fi
) &
exec python3 -m http.server 8080 --bind 127.0.0.1 --directory "$DIR/lichtblick"
