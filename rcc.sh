#!/bin/sh
set -eu
root=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)
python="$root/.venv/bin/python"
if [ ! -x "$python" ]; then python=python3; fi
exec "$python" -I -X utf8 "$root/rcc/__main__.py" "$@"
