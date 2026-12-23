#!/usr/bin/env bash
# Choose or change the DAC board on this bench:
#   bash choose_dac.sh              asks which one
#   bash choose_dac.sh 2channel     (or 4channel) sets it directly
# Writes dac.json here. Git ignores it; the DAC driver reads it at startup.
set -euo pipefail
cd "$(dirname "$0")"

dac=${1:-}
if [[ -z $dac ]]; then
  PS3='Type the number of your DAC: '
  select dac in 4channel 2channel; do [[ -n $dac ]] && break; done
fi

settings=contrib/hardware/dac_$dac.json
[[ -f $settings ]] || { echo 'The DAC must be 4channel or 2channel.' >&2; exit 1; }
[[ ! -f dac.json ]] || cp dac.json dac.json.bak    # in case you edited it
cp "$settings" dac.json
echo "DAC set to $dac in $PWD/dac.json"
