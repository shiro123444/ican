#!/bin/bash
# 升级 replayd：先停（会发中位），再起。回放中会中断，属预期。
cd "$(dirname "$0")" || exit 1
bash replay_stop.sh
bash replay_start.sh "$@"
