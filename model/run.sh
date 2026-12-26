#!/usr/bin/env bash
set -eu
root="$(cd "$(dirname "$0")/.." && pwd)"
py="${LOWLEVEL_PYTHON:-$root/.venv/bin/python}"
if [ ! -x "$py" ]; then py=python3; fi
gui="$root/HL3606_24/gui"
case "${1:-panel}" in
  build) shift; exec "$py" "$gui/build_routed.py" "$@" ;;
  panel) exec "$py" "$gui/routed_control.py" --panel ;;
  gui) exec "$py" "$gui/servo_gui.py" ;;
  test) cd "$gui"; exec "$py" -m unittest test_routed test_joint_controller test_hand_routes test_hand ;;
  *) exec "$py" "$gui/routed_control.py" "$@" ;;
esac
