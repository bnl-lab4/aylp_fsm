"""Where anyloop is, and how a config has to look for it.

The same calibration and steering tools are used in two repos:
  * the FSL bench fork of anyloop, which has every device built in;
  * the aylp_fsm plugin, whose devices are loaded from files by a main anyloop.
"""
import copy
import json
import os
from pathlib import Path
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
