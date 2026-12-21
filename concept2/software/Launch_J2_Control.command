#!/bin/zsh
cd "$(dirname "$0")" || exit 1
motor_python="../../.venv/bin/python"
if [[ ! -x "$motor_python" ]]; then
  motor_python="python3"
fi
if [[ "$1" == "--legacy" ]]; then
  exec "$motor_python" j2_control.py
fi
exec "$motor_python" compact_control.py
