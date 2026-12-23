#!/usr/bin/env bash
# Set up the FSM plugin with its own anyloop and camera plugin, on Ubuntu or
# Debian (64-bit Intel/AMD). As your normal user:
#   bash setup/setup_aylp_fsm.sh
# Everything goes in ~/aylp-fsm-system, which must stay there afterwards.
# Nothing here drives the DAC, and your other checkouts are left alone.
set -Eeuo pipefail
[[ $(uname -m) == x86_64 && $EUID != 0 ]] || { echo 'Use 64-bit Intel/AMD Linux, not as root.'; exit 1; }
base="$HOME/aylp-fsm-system"
prefix="$base/install"
plugins="$prefix/lib/anyloop"

# ---- Helpers: a setup window on a desktop, plain text without one (e.g. SSH) ----
has_window() { [[ -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]]; }
fail() {
  ((BASH_SUBSHELL == 0)) || exit 1    # the main script reports it, once
  echo "Setup stopped: $1" >&2
  if has_window; then zenity --error --text="Setup stopped. The terminal shows why." || true; fi
  exit 1
}
step() {    # step PERCENT MESSAGE
  echo "== $2"
  printf '%s\n# %s\n' "$1" "$2" >&3 2>/dev/null || true
}
trap 'fail "error at line $LINENO"' ERR
trap '' PIPE    # closing the progress window must not stop the setup
exec 3>/dev/null
sudo apt-get update
sudo apt-get install -y zenity pciutils usbutils

# ---- Choose the hardware ----
cards=$(lspci -Dd ::0701 | paste -sd '|')    # 0701 = parallel port
camera=$({ lsusb -d 03c3: || true; } | cut -d ' ' -f 7- | paste -sd ',')    # 03c3 = ZWO
card='' dac=''
if has_window; then
  # Ask again until both menus have been used.
  until [[ $card == *[[:alnum:]]* && $dac == *channel ]]; do
    answers=$(zenity --forms --title='FSM plugin setup' --width=600 --separator='|' \
      --text="Choose the hardware on this bench.\nCamera found: ${camera:-none}" \
      --add-combo='PCIe card' --combo-values="${cards:-None connected}" \
      --add-combo='DAC' --combo-values='4channel|2channel') || { echo 'Cancelled.'; exit 0; }
    IFS='|' read -r card dac <<< "$answers"
  done
  exec 3> >(zenity --progress --title='FSM plugin setup' --width=600 --auto-close --no-cancel || true)
fi

# ---- Install ----
step 10 'Installing build tools and libraries'
sudo apt-get install -y git build-essential meson ninja-build pkg-config \
  libjson-c-dev libgsl-dev libusb-1.0-0-dev poppler-utils \
  python3 python3-numpy python3-scipy python3-matplotlib

step 30 'Downloading the source code'
# Git stops here rather than overwrite edited files or merge local commits.
download() {    # download REPO VERSION
  [[ -d $base/$1 ]] || git clone "https://github.com/bnl-lab4/$1.git" "$base/$1"
  git -C "$base/$1" fetch origin
  git -C "$base/$1" checkout "$2"
}
mkdir -p "$base"
download anyloop 6d801f807114f357c2115454cc97590732b0f1d0
download aylp_asi 376daded09e3d7a7e9606ea5044ff689da9e7834
download aylp_fsm main
git -C "$base/aylp_fsm" merge --ff-only origin/main
# The camera plugin builds against anyloop's headers; aylp_fsm has its own.
[[ -e $base/aylp_asi/libaylp ]] || ln -s "$base/anyloop/libaylp" "$base/aylp_asi/libaylp"

build() {    # build REPO
  local reconfigure=()
  if [[ -f $base/$1/build/meson-private/coredata.dat ]]; then reconfigure=(--reconfigure); fi
  meson setup "${reconfigure[@]}" "$base/$1/build" "$base/$1" --prefix "$prefix" --libdir lib
  meson compile -C "$base/$1/build"
  meson test -C "$base/$1/build" --print-errorlogs
  meson install -C "$base/$1/build"
}
step 40 'Building anyloop';           build anyloop
step 55 'Building the FSM plugin';    build aylp_fsm
step 70 'Building the camera plugin'; build aylp_asi

step 80 'Installing the camera USB rules'
sdk="$base/aylp_asi/libasi/lib"
sudo install -m 644 "$sdk/asi.rules" /etc/udev/rules.d/99-asi.rules
sudo udevadm control --reload-rules
python3 -c 'import ctypes, sys; ctypes.CDLL(sys.argv[1])' "$sdk/x64/libASICamera2.so"    # does it load?

step 85 'Testing the plugin without hardware'
python3 "$base/aylp_fsm/to_bundle_config.py" --prefix "$plugins" \
  "$base/aylp_fsm/contrib/conf_fsm_example.json" -o "$base/smoke.json"
timeout 20 "$prefix/bin/anyloop" "$base/smoke.json"

# A launcher, so you always run this anyloop and not another one.
printf '#!/usr/bin/env bash\nexec %q "$@"\n' "$prefix/bin/anyloop" > "$base/run-anyloop.sh"
chmod +x "$base/run-anyloop.sh"

step 90 'Saving the hardware choices'
bash "$base/aylp_fsm/choose_dac.sh" "$dac" || echo "Choose the DAC later: bash $base/aylp_fsm/choose_dac.sh"
if [[ -n $cards ]]; then bash "$base/aylp_fsm/choose_pcie.sh" "$card" || echo "Choose the card later: bash $base/aylp_fsm/choose_pcie.sh"
else echo "No PCIe card connected. Later: bash $base/aylp_fsm/choose_pcie.sh"; fi

step 100 'Done'
if [[ -r /sys/kernel/security/lockdown ]] && ! grep -qF '[none]' /sys/kernel/security/lockdown; then
  echo 'WARNING: the DAC needs kernel lockdown off. Turn off Secure Boot in the BIOS.'
fi
echo "Setup finished. Start anyloop with $base/run-anyloop.sh"
echo 'Reconnect the camera, then check the DAC voltages and calibrate.'
echo 'aylp_asi does not publish timing: use calibrated numerical fs/delay settings.'
