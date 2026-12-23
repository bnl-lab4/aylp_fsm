#!/usr/bin/env bash
# Choose or change the PCIe parallel card that drives the DAC:
#   bash choose_pcie.sh                  asks which connected card
#   bash choose_pcie.sh 0000:06:00.2     sets it directly
# Writes pcie.json here. Git ignores it; the DAC driver reads it at startup.
set -euo pipefail
cd "$(dirname "$0")"

card=${1:-}
if [[ -z $card ]]; then
  mapfile -t cards < <(lspci -Dd ::0701)    # 0701 = parallel port
  [[ ${#cards[@]} -gt 0 ]] || { echo 'No PCIe parallel card is connected.' >&2; exit 1; }
  PS3='Type the number of your card: '
  select card in "${cards[@]}"; do [[ -n $card ]] && break; done
fi

address=${card%% *}    # the first word; the rest is the card's name
[[ $address =~ ^[0-9a-f]{4}:[0-9a-f]{2}:[0-9a-f]{2}\.[0-7]$ ]] ||
  { echo 'The card address must look like 0000:06:00.2' >&2; exit 1; }
echo "{\"pci\": \"$address\"}" > pcie.json
echo "PCIe card set to $address in $PWD/pcie.json"
