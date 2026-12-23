#!/usr/bin/env bash
# Calibrate steering on this bench. THIS MOVES THE MIRROR.
#   bash calibrate.sh                  asks which beam
#   bash calibrate.sh dc               continuous beam (DC), 200 us exposure
#   bash calibrate.sh 1000hz_20pct     1000 Hz at 20%, 1 ms exposure
#   bash calibrate.sh 100hz_80pct      100 Hz at 80%
#   bash calibrate.sh 1hz_20pct        1 Hz at 20%: set the beam to CONTINUOUS for this
# Add --center if the beam is off the camera or cut off by its edge. It searches
# for the beam with the mirror, and steering then starts at the voltage it found.
# Without it steering starts at 0 V, and the loop itself corrects a small offset.
#
# It picks the frame size that contains the beam, measures how far the mirror
# moves per volt and the delay of the loop, and saves all of it to the steering
# profiles. Ctrl-C stops it. It parks the mirror at 0 V at the end, even if it is
# stopped or fails.
set -euo pipefail
cd "$(dirname "$0")"
profiles=contrib/steering/configurations/support

beam='' center=() stop=''
while (($#)); do
  case $1 in
    --center) center=(--center) ;;
    --wizard) stop=$2; shift ;;    # the setup wizard has already asked
    -*) echo 'Usage: bash calibrate.sh [BEAM] [--center]' >&2; exit 1 ;;
    *) beam=$1 ;;
  esac
  shift
done
if [[ -z $beam ]]; then
  PS3='Type the number of your beam: '
  select beam in dc 1000hz_20pct 100hz_80pct 1hz_20pct; do [[ -n $beam ]] && break; done
fi
[[ -n $beam && -f $profiles/calibrate_$beam.json ]] ||
  { echo 'The beam must be dc, 1000hz_20pct, 100hz_80pct or 1hz_20pct.' >&2; exit 1; }
for file in dac pcie camera; do
  [[ -f $file.json ]] || { echo "First run: bash choose_$file.sh" >&2; exit 1; }
done

options=("${center[@]}")
if [[ -n $stop ]]; then
  options+=(--progress --stop-file "$stop")
  ask=(-A)
else
  if ((${#center[@]})); then reach='up to 10 V while it searches for the beam'
  else reach='up to 1 V each way'; fi
  echo "This moves the mirror, by $reach. Before you start:"
  echo '  - the DAC voltages have been checked'
  echo '  - the laser is on, and it is safe for the beam to move that far'
  echo '  - nothing else is using the camera or the DAC'
  read -rp 'Type yes to start: ' answer
  [[ $answer == yes ]] || { echo 'Not started.'; exit 1; }
  ask=()
fi

# Realtime priority on core 2, the same way steering runs.
exec sudo "${ask[@]}" chrt -f 80 taskset -c 2 python3 \
  contrib/calibration-scripts/tools/run_calibration_suite.py \
  "$profiles/calibrate_$beam.json" "${options[@]}"
