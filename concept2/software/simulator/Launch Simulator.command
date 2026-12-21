#!/bin/zsh
cd "$(dirname "$0")" || exit 1
sim_python="../../../.venv/bin/python"
if [[ ! -x "$sim_python" ]]; then
  sim_python="python3"
fi
if ! "$sim_python" -c 'import numpy' 2>/dev/null; then
  echo 'Install NumPy first: python3 -m pip install numpy'
  read -r '?Press Return to close.'
  exit 1
fi
"$sim_python" ulna_simulator.py
