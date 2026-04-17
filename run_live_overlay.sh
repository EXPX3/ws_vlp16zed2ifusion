#!/usr/bin/env bash
set -euo pipefail

VENV="/home/gvb/Documents/robotspace/venvs/praktikum_flightplanning_venv"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

exec "${VENV}/bin/python" "${SCRIPT_DIR}/live_vlp16_zed_overlay.py" "$@"
