#!/usr/bin/env python3
"""Park, recenter the camera ROI, then start a pulsed steering run."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[3]
PROFILES = ROOT / "contrib" / "steering" / "configurations"
sys.path.insert(0, str(ROOT / "contrib" / "calibration-scripts" / "tools"))
sys.dont_write_bytecode = True    # these run as root; leave no root-owned cache
import host    # noqa: E402

ANYLOOP = host.ANYLOOP
FIND_ROI = ROOT / "contrib" / "calibration-scripts" / "tools" / "find_roi.py"
RUNS = {
	"live": PROFILES / "steering_par_fsp.json",
	"100hz_80pct": PROFILES / "run_100hz_80pct.json",
    "1000hz_20pct": PROFILES / "run_1000hz_20pct.json",
    "dc": PROFILES / "run_dc.json",
    "1hz_20pct": PROFILES / "run_1hz_20pct.json",
}


def main():
    parser = argparse.ArgumentParser(
        description="Park the FSM, recenter the ROI, then start steering")
    parser.add_argument("waveform", choices=RUNS)
    parser.add_argument("--settle", type=float, default=2.0,
                        help="seconds to settle before ROI capture")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    run_config = RUNS[args.waveform]
    for path in (ANYLOOP, host.PARK, FIND_ROI, run_config):
        if not path.is_file():
            raise SystemExit(f"required file not found: {path}")
    profile = json.loads(run_config.read_text())
    missing = host.uncalibrated(profile)
    if missing:
        message = (f"{run_config.name} has not been calibrated on this bench "
                   f"({', '.join(missing)}). Run: bash {ROOT}/calibrate.sh")
        if not args.dry_run:
            raise SystemExit(message)
        print(f"WARNING: {message}")
    if not args.dry_run and os.geteuid() != 0:
        raise SystemExit(
            "The MMIO DAC backend requires root. Re-run as:\n\n  "
            f"sudo chrt -f 80 taskset -c 2 {sys.executable} "
            f"{Path(__file__).resolve()} {args.waveform}")

    # Not at 0 V: at the voltage that centres the beam, where steering starts.
    volts = host.steering_volts(profile)
    print(f"[mirror] {volts[0]:+.3f}, {volts[1]:+.3f} V", flush=True)
    park = [str(ANYLOOP), "-p",
            str(host.PARK if args.dry_run else host.write_park(volts))]
    recenter = [
        sys.executable, str(FIND_ROI), "--settle", str(args.settle),
        "--ref-config", str(run_config), "--write",
        "--config", str(run_config),
    ]
    run = [str(ANYLOOP), "-p", str(run_config)]
    for label, command in (("park FSM", park),
                           ("recenter ROI", recenter),
                           ("start steering", run)):
        print(f"[{label}] {' '.join(command)}", flush=True)
        if args.dry_run:
            continue
        if command[0] != str(ANYLOOP):
            subprocess.run(command, cwd=ROOT, check=True)
            continue
        # Converted here, after the ROI has been written into the config.
        settings = json.loads(Path(command[-1]).read_text())
        host.make_output_folders(settings)
        config = host.write_temporary(settings)
        try:
            subprocess.run([*command[:-1], str(config)], cwd=ROOT, check=True)
        finally:
            config.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
