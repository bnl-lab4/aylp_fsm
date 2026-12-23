"""Where anyloop is, and how a config has to look for it.

The same calibration and steering tools are used in two repos:
  * the FSL bench fork of anyloop, which has every device built in;
  * the aylp_fsm plugin, whose devices are loaded from files by a main anyloop.
"""
import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[3]
PLUGIN = (ROOT / "aylp_fsm.map").is_file()
ANYLOOP = ROOT / ("install/bin/anyloop" if PLUGIN else "build/anyloop")
DEVICES = ROOT / ("install/lib/anyloop" if PLUGIN else "build")
STAGING = ROOT / "data" / "calibration" / "run_staging"


def convert(config):
    """A copy of a config that this repo's anyloop can load."""
    config = copy.deepcopy(config)
    if PLUGIN:
        sys.path.insert(0, str(ROOT))
        from to_bundle_config import rewrite_uri
    for stage in config.get("pipeline", []):
        uri = stage.get("uri", "")
        if uri.startswith("file:") and uri.endswith("/asi_source.so"):
            stage["uri"] = f"file:{DEVICES}/asi_source.so"
        elif PLUGIN:
            stage["uri"] = rewrite_uri(uri, str(DEVICES))[0]
    return config


def write_temporary(config):
    """Write a converted config to a temporary file. The caller deletes it."""
    STAGING.mkdir(parents=True, exist_ok=True)
    fd, name = tempfile.mkstemp(prefix=".run-", suffix=".json", dir=STAGING)
    with os.fdopen(fd, "w", encoding="utf-8") as stream:
        json.dump(convert(config), stream, indent="\t")
        stream.write("\n")
    return Path(name)


PARK = ROOT / "contrib/calibration-scripts/configurations/conf_parport_dac_park.json"


def park_config(volts):
    """A config that puts the mirror at [y, x] volts and leaves it there."""
    config = json.loads(PARK.read_text(encoding="utf-8"))
    for stage in config["pipeline"]:
        if stage.get("uri") == "anyloop:parport_dac":
            hold_at(stage["params"], volts)
    return config


def hold_at(dac, volts):
    """Make a parport_dac work around [y, x] volts, with range left for 1 V more."""
    dac["offset"] = [float(value) for value in volts]
    if max(map(abs, volts)) > 4:
        dac["range"] = "+-10"
        if "range_max" in dac:
            dac["range_max"] = "+-10"
    else:
        dac["range"] = "+-5"


def steering_volts(config):
    """The voltage a steering profile works around, which centres the beam."""
    for stage in config.get("pipeline", []):
        if stage.get("uri") == "anyloop:parport_dac":
            return [float(value) for value in stage["params"].get("offset", [0, 0])]
    return [0.0, 0.0]


def write_park(volts):
    """Write a config that parks at volts to the staging folder."""
    STAGING.mkdir(parents=True, exist_ok=True)
    path = STAGING / "park.json"
    path.write_text(json.dumps(park_config(volts), indent="\t") + "\n", encoding="utf-8")
    give_back(path)
    return path


def give_back(path):
    """Under sudo, leave a file owned by the person who ran it, not by root."""
    uid, gid = os.environ.get("SUDO_UID"), os.environ.get("SUDO_GID")
    if os.geteuid() == 0 and uid and gid:
        os.chown(path, int(uid), int(gid), follow_symlinks=False)


def make_output_folders(config):
    """Create the folders a run writes to. A fresh download does not have them."""
    for stage in config.get("pipeline", []):
        for key in ("filename", "wiener_out", "wiener_trace"):
            name = stage.get("params", {}).get(key)
            if not name:
                continue
            folder = (ROOT / name).parent
            missing = [path for path in (folder, *folder.parents) if not path.exists()]
            folder.mkdir(parents=True, exist_ok=True)
            for path in missing:
                give_back(path)


def uncalibrated(config):
    """The fsp settings that still need calibrating, as a list of names."""
    missing = []
    for stage in config.get("pipeline", []):
        if stage.get("uri") == "anyloop:fsp":
            params = stage.get("params", {})
            missing += [key for key in ("delay", "fs")
                        if params.get(key) == "uncalibrated"]
    return missing


def main():
    """host.py park PROFILE: hold the mirror where that steering profile starts."""
    if len(sys.argv) != 3 or sys.argv[1] != "park":
        sys.exit("usage: host.py park PROFILE.json")
    profile = json.loads(Path(sys.argv[2]).read_text(encoding="utf-8"))
    config = write_temporary(park_config(steering_volts(profile)))
    try:
        sys.exit(subprocess.run([str(ANYLOOP), str(config)], cwd=ROOT).returncode)
    finally:
        config.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
