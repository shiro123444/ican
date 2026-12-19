#!/bin/bash
cd "$(dirname "$0")" || exit 1
if systemctl --user is-enabled --quiet racecar-web.service 2>/dev/null; then
  exec systemctl --user stop racecar-web.service
fi
# Match the actual Python entry point, only in this workspace. Never kill a
# different instance or interrupt an in-progress vehicle shutdown with SIGKILL.
web_pids() {
  local pid
  while read -r pid; do
    [[ $(readlink "/proc/$pid/cwd") == "$PWD" ]] && echo "$pid"
  done < <(pgrep -u "$(id -u)" -f '(^|/)python3(\.[0-9]+)? ([-][^ ]+ |faulthandler )*([^ ]*/)?racecar_web[.]py( |$)')
}
mapfile -t pids < <(web_pids)
(( ${#pids[@]} )) || exit 0
kill -TERM "${pids[@]}" 2>/dev/null
for ((i=0; i<150; i++)); do
  [[ -z $(web_pids) ]] && exit 0
  sleep .2
done
echo 'Web 退出超时，已取消重启，请检查车辆与 web.log' >&2
exit 1
