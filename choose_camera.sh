#!/usr/bin/env bash
# Choose or change the ZWO camera (close anyloop first):
#   bash choose_camera.sh        asks which connected camera
#   bash choose_camera.sh 'ZWO ASI290MM (serial 0123456789abcdef)'
# Writes camera.json here. Git ignores it; the camera driver reads it at startup.
set -euo pipefail
cd "$(dirname "$0")"

camera=${1:-}
if [[ -z $camera ]]; then
  list=$(python3 contrib/camera_pcie_hardware/list_cameras.py)
  [[ -n $list ]] || { echo 'No usable ZWO camera is connected.' >&2; exit 1; }
  mapfile -t cameras <<< "$list"
  PS3='Type the number of your camera: '
  select camera in "${cameras[@]}"; do [[ -n $camera ]] && break; done
fi

pattern='^([^"\]+) \((serial ([0-9a-f]{16})|no serial(, number ([0-9]+))?)\)$'
[[ $camera =~ $pattern ]] ||
  { echo "The camera must look like 'ZWO ASI290MM (serial 0123456789abcdef)'" >&2; exit 1; }
name=${BASH_REMATCH[1]} serial=${BASH_REMATCH[3]} number=${BASH_REMATCH[5]}
{
  printf '{"camera_name": "%s"' "$name"
  [[ -z $serial ]] || printf ', "camera_serial": "%s"' "$serial"
  [[ -z $number ]] || printf ', "camera_index": %s' "$number"
  echo '}'
} > camera.json
echo "Camera set to $camera in $PWD/camera.json"
echo 'If this is a different camera than before, recalibrate before steering.'
