#!/bin/zsh
cd "$(dirname "$0")" || exit 1
motor_python="../../.venv/bin/python"
if [[ ! -x "$motor_python" ]]; then
  motor_python="python3"
fi
"$motor_python" two_motor_control.py
