#!/bin/bash
# 启动车端 Web 控制台（后台常驻）
cd "$(dirname "$0")" || exit 1
# Full-mode startup ensures replayd and blackboxd after the lightweight gate.
# 已安装用户服务时只走 systemd；不要同时启用旧 cron。
if systemctl --user is-enabled --quiet racecar-web.service 2>/dev/null; then
  if (( $# )); then
    echo '服务模式下请在 systemd 单元中设置启动参数' >&2
    exit 1
  fi
  exec systemctl --user restart racecar-web.service
fi
bash web_stop.sh || exit 1
setsid nohup bash web_run.sh "$@" >> web.log 2>&1 < /dev/null &
sleep 3
if ! pgrep -u "$(id -u)" -f '(^|/)python3(\.[0-9]+)? .*racecar_web[.]py( |$)' >/dev/null; then
  echo 'Web 启动未确认，请检查 web.log' >&2
  exit 1
fi
IP=$(hostname -I | awk '{print $1}')
echo "======================================"
echo "  Web 控制台:  http://$IP:8088"
echo "  日志文件:    $(pwd)/web.log"
echo "  停止服务:    bash web_stop.sh"
echo "======================================"
