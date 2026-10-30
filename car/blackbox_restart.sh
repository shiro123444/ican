#!/bin/bash
# 升级 blackboxd：先停（收尾当前文件），再起。
cd "$(dirname "$0")" || exit 1
bash blackbox_stop.sh
bash blackbox_start.sh "$@"
