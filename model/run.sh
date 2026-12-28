#!/usr/bin/env bash
set -eu
root="$(cd "$(dirname "$0")/.." && pwd)"
py="${LOWLEVEL_PYTHON:-$root/.venv/bin/python}"
if [ ! -x "$py" ]; then py=python3; fi
gui="$root/HL3606_24/gui"
export LOWLEVEL_SIM_MODEL=legacy
case "${1:-}" in
  v49|v49-wrist)
    export LOWLEVEL_SIM_MODEL="$1"
    shift
    case "${1:-}" in
      test) exec "$py" "$root/model/v49_hl3606/test_tendons.py" ;;
      gui|build) echo "V49 仅支持离线仿真，重建请使用 rebuild.py" >&2; exit 2 ;;
    esac
    if [ "$LOWLEVEL_SIM_MODEL" = v49-wrist ]; then
      case "${1:-}" in
        panel|--panel) echo "活动腕请使用 --viewer 或 --angles" >&2; exit 2 ;;
        "") set -- --viewer ;;
      esac
    fi
    ;;
esac
case "${1:-panel}" in
  build) shift; exec "$py" "$gui/build_routed.py" "$@" ;;
  panel) exec "$py" "$gui/routed_control.py" --panel ;;
  gui) exec "$py" "$gui/servo_gui.py" ;;
  test) cd "$gui"; exec "$py" -m unittest test_routed test_joint_controller test_hand_routes test_hand ;;
  *) exec "$py" "$gui/routed_control.py" "$@" ;;
esac
