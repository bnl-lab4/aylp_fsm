#!/usr/bin/env bash
# Set up the FSM plugin next to anyloop, on Ubuntu or Debian (64-bit
# Intel/AMD). As your normal user:
#   bash setup/setup_aylp_fsm.sh [ANYLOOP_FOLDER]
# On a desktop this opens the setup wizard (setup_wizard.py), which runs this
# script again with --install and --calibrate. Without one (e.g. SSH) it uses ANYLOOP_FOLDER,
# or the anyloop next to this repo, or else downloads anyloop from the main repo.
#
# This file also works alone: it then downloads the plugin to
# ~/aylp-fsm-system/aylp_fsm first.
#
# The anyloop source you choose is only read. Everything built goes in this
# repo (build*, install, run-anyloop.sh), which must stay where it is afterwards.
# Only --calibrate drives the DAC, and the wizard asks first.
set -Eeuo pipefail
[[ $(uname -m) == x86_64 && $EUID != 0 ]] || { echo 'Use 64-bit Intel/AMD Linux, not as root.'; exit 1; }
github=${AYLP_GITHUB:-https://github.com/bnl-lab4}
anyloop_version=6d801f807114f357c2115454cc97590732b0f1d0    # the ones tested with this plugin
asi_version=376daded09e3d7a7e9606ea5044ff689da9e7834

# ---- Helpers ----
fail() {
  ((BASH_SUBSHELL == 0)) || exit 1    # the main script reports it, once
  echo "Setup stopped: $1" >&2
  exit 1
}
step() {    # step PERCENT MESSAGE; the wizard reads the @@ lines
  if [[ -n ${ANYLOOP_WIZARD:-} ]]; then echo "@@ $1 $2"; else echo "== $2"; fi
}
sudo() {    # the wizard asks for the password in a window
  if [[ -n ${ANYLOOP_WIZARD:-} ]]; then command sudo -A "$@"; else command sudo "$@"; fi
}
building=''    # what to say instead, while building an anyloop we did not choose
trap 'fail "${building:-error at line $LINENO}"' ERR

# Install only the packages that are missing. Naming one that is already here
# would upgrade it, and on a partly updated system that can make apt remove
# other programs. --no-remove makes apt stop instead of removing anything.
install_missing() {
  local package missing=()
  for package in "$@"; do
    [[ $(dpkg-query -W -f='${db:Status-Status}' "$package" 2>/dev/null) == installed ]] || missing+=("$package")
  done
  if ((${#missing[@]} == 0)); then echo 'Already installed.'; return; fi
  echo "Installing: ${missing[*]}"
  sudo apt-get update
  sudo apt-get install -y --no-remove "${missing[@]}" ||
    fail "apt could not install these without removing other packages, or failed: ${missing[*]}"
}

# An anyloop source folder this plugin can be added to. The FSL bench fork
# (it has devices/fsp.c) is not one: the FSM devices are already built in.
usable() { [[ -f $1/meson.build && -f $1/libaylp/thread_pool.c && ! -e $1/devices/fsp.c ]]; }

download() {    # download REPO VERSION FOLDER
  # Into a temporary name first, so a broken download is never mistaken for a repo.
  local partial
  partial=$(mktemp -d "$3.partial-XXXXXX")
  git clone "$github/$1.git" "$partial"
  git -C "$partial" checkout -q "$2"
  chmod 755 "$partial"
  mv -T "$partial" "$3"
}

# ---- Running alone: download the plugin, then hand over to its own copy ----
plugin=$(cd "$(dirname "${BASH_SOURCE[0]:-.}")/.." && pwd)
if [[ ! -f $plugin/aylp_fsm.map || ! -f $plugin/setup/setup_wizard.py ]]; then
  plugin="$HOME/aylp-fsm-system/aylp_fsm"
  if [[ -e $plugin ]]; then
    echo "Using the plugin already in $plugin"
  else
    install_missing git
    echo "Downloading the FSM plugin to $plugin"
    mkdir -p "$(dirname "$plugin")"
    download aylp_fsm main "$plugin"
  fi
  [[ -f $plugin/setup/setup_wizard.py ]] ||
    fail "$plugin is an older version. Update it with: git -C $plugin pull --ff-only"
  exec bash "$plugin/setup/setup_aylp_fsm.sh" "$@"
fi
base=$(dirname "$plugin")    # where anyloop and the camera plugin sit alongside
prefix="$plugin/install"
plugins="$prefix/lib/anyloop"

build() {    # build SOURCE BUILD_FOLDER [MESON_OPTION...]
  local reconfigure=()
  if [[ -f $2/meson-private/coredata.dat ]]; then
    # a build made from another folder cannot be reused
    if [[ $(cat "$2/source-folder" 2>/dev/null) == "$1" ]]; then reconfigure=(--reconfigure)
    else mv "$2" "$2-old-$(date +%Y%m%d-%H%M%S)"; fi
  fi
  local options=("$2" "$1" --prefix "$prefix" --libdir lib "${@:3}")
  if ((${#reconfigure[@]})) && ! meson setup --reconfigure "${options[@]}"; then
    # a build folder from an older version may not know today's options
    mv "$2" "$2-old-$(date +%Y%m%d-%H%M%S)"
    reconfigure=()
  fi
  if ((${#reconfigure[@]} == 0)); then meson setup "${options[@]}"; fi
  echo "$1" > "$2/source-folder"
  meson compile -C "$2"
  meson test -C "$2" --print-errorlogs
}

# ---- Install ----
install_plugin() {    # install_plugin ANYLOOP CARD DAC; ANYLOOP is a folder or "download"
  local anyloop=$1 card=$2 dac=$3 folder symbol missing='' exported
  step 5 'Installing build tools and libraries'
  install_missing git build-essential meson ninja-build pkg-config pciutils usbutils \
    libjson-c-dev libgsl-dev libusb-1.0-0-dev poppler-utils \
    python3 python3-numpy python3-scipy python3-matplotlib

  if [[ $anyloop == download ]]; then
    step 20 'Downloading anyloop from the main repo'
    for folder in "$base/anyloop" "$base/anyloop-main"; do
      if usable "$folder"; then anyloop=$folder; echo "Already downloaded: $folder"; break; fi
      if [[ ! -e $folder ]]; then
        download anyloop "$anyloop_version" "$folder"
        anyloop=$folder
        break
      fi
    done
    [[ $anyloop != download ]] || fail "$base/anyloop and $base/anyloop-main are both in use by something else"
  fi
  [[ -d $anyloop ]] || fail "there is no folder $anyloop"
  anyloop=$(cd "$anyloop" && pwd)
  [[ ! -e $anyloop/devices/fsp.c ]] || fail "$anyloop already has the FSM devices built in, so it does not need this plugin"
  usable "$anyloop" || fail "$anyloop is not an anyloop source folder, or is too old for this plugin"

  step 30 'Downloading the camera plugin'
  if [[ -e $base/aylp_asi ]]; then echo "Using $base/aylp_asi"
  else download aylp_asi "$asi_version" "$base/aylp_asi"; fi
  # It builds against anyloop's headers; aylp_fsm has its own.
  # The link may be left from an earlier run with another anyloop.
  [[ -e $base/aylp_asi/libaylp && ! -L $base/aylp_asi/libaylp ]] || ln -sfn "$anyloop/libaylp" "$base/aylp_asi/libaylp"

  step 40 'Building anyloop'
  building="the anyloop in $anyloop does not build as it is. Fix it, choose another one, or download the main one"
  build "$anyloop" "$plugin/build-anyloop"
  building=''
  # What the plugin takes from anyloop at run time; see README.md.
  exported=$(nm -D --defined-only "$plugin/build-anyloop/anyloop" | awk '{print $3}')
  for symbol in alloc_check aylp_type_from_string aylp_units_from_string get_contiguous_bytes \
      log_get_level log_impl pretty_matrix pretty_matrix_uchar pretty_vector \
      task_enqueue task_runner xcalloc xfree_impl xmalloc xrealloc xstrdup; do
    grep -qx "$symbol" <<< "$exported" || missing+=" $symbol"
  done
  [[ -z $missing ]] || fail "the anyloop in $anyloop is too old for this plugin (missing:$missing)"
  # Only the program: some versions' own install step writes outside $prefix.
  install -D -m 755 "$plugin/build-anyloop/anyloop" "$prefix/bin/anyloop"
  step 55 'Building the FSM plugin'
  local sdk="$base/aylp_asi/libasi/lib"
  build "$plugin" "$plugin/build" -Dasi_sdk_dir="$sdk/x64"
  [[ -f $plugin/build/asi_source.so ]] || fail 'the camera source was not built'
  meson install -C "$plugin/build"
  cp -a "$sdk"/x64/libASICamera2.so* "$plugins/"
  step 75 'Building the camera plugin'
  build "$base/aylp_asi" "$plugin/build-camera"
  meson install -C "$plugin/build-camera"

  step 85 'Installing the camera USB rules'
  sudo install -m 644 "$sdk/asi.rules" /etc/udev/rules.d/99-asi.rules
  sudo udevadm control --reload-rules
  sudo udevadm trigger --action=add --subsystem-match=usb --attr-match=idVendor=03c3    # apply to connected cameras
  sudo udevadm settle
  python3 -c 'import ctypes, sys; ctypes.CDLL(sys.argv[1])' "$sdk/x64/libASICamera2.so"    # does it load?

  step 90 'Testing the plugin without hardware'
  python3 "$plugin/to_bundle_config.py" --prefix "$plugins" \
    "$plugin/contrib/conf_fsm_example.json" -o "$prefix/smoke.json"
  timeout 20 "$prefix/bin/anyloop" "$prefix/smoke.json"

  # A launcher, so you always run this anyloop and not another one.
  printf '#!/usr/bin/env bash\nexec %q "$@"\n' "$prefix/bin/anyloop" > "$plugin/run-anyloop.sh"
  chmod +x "$plugin/run-anyloop.sh"

  step 95 'Saving the hardware choices'
  if [[ -n $dac ]]; then bash "$plugin/choose_dac.sh" "$dac"
  else echo "Choose the DAC later: bash $plugin/choose_dac.sh"; fi
  if [[ -n $card ]]; then bash "$plugin/choose_pcie.sh" "$card"
  else echo "Choose the PCIe card later: bash $plugin/choose_pcie.sh"; fi
  # Which camera could not be asked before now: ZWO's library finds them.
  local cameras=()
  mapfile -t cameras < <(python3 "$plugin/contrib/camera_pcie_hardware/list_cameras.py")
  if ((${#cameras[@]} == 1)); then bash "$plugin/choose_camera.sh" "${cameras[0]}"
  else echo "${#cameras[@]} cameras connected. Choose one with: bash $plugin/choose_camera.sh"; fi

  step 100 'Done'
  if [[ -r /sys/kernel/security/lockdown ]] && ! grep -qF '[none]' /sys/kernel/security/lockdown; then
    echo 'WARNING: the DAC needs kernel lockdown off. Turn off Secure Boot in the BIOS.'
  fi
  echo "Setup finished. Start anyloop with $plugin/run-anyloop.sh"
  echo "Steering stays off until you check the DAC voltages and run: bash $plugin/calibrate.sh"
}

# ---- Start ----
case ${1:-} in
  --install) install_plugin "${2:-download}" "${3:-}" "${4:-}" ;;
  --calibrate) exec bash "$plugin/calibrate.sh" "$2" --wizard "$3" ;;
  -*) echo 'Usage: bash setup/setup_aylp_fsm.sh [ANYLOOP_FOLDER]'; exit 1 ;;
  *)
    if [[ -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]]; then
      install_missing python3 python3-tk pciutils usbutils
      trap - ERR
      exec python3 "$plugin/setup/setup_wizard.py" "$@"
    fi
    install_plugin "${1:-download}" '' '' ;;    # "download" uses the anyloop next door if there is one
esac
