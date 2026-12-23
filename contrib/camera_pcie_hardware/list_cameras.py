#!/usr/bin/env python3
"""List the connected ZWO cameras, one per line, for choose_camera.sh.

Lines look like "ZWO ASI290MM (serial 0123456789abcdef)". Some cameras have no
serial number: those say "(no serial)", or "(no serial, number 1)" when several
share a name and only their position in ZWO's list tells them apart.
Close anyloop first: reading a serial number opens the camera.
"""
import ctypes
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
NO_SERIAL = 16    # ASI_ERROR_GENERAL_ERROR


def load_library():
    installed = ROOT / "install/lib/anyloop/libASICamera2.so"    # the aylp_fsm plugin
    if installed.exists():
        return ctypes.CDLL(str(installed))
    try:
        return ctypes.CDLL("libASICamera2.so")
    except OSError:    # not installed system-wide: look where meson.build does
        folder = re.search(r"^asi_sdk_dir = '(.*)'",
                           (ROOT / "meson.build").read_text(), re.M)[1]
        return ctypes.CDLL(f"{folder}/libASICamera2.so")


def main():
    asi = load_library()
    cameras = []    # (name, serial or None, position)
    for i in range(asi.ASIGetNumOfConnectedCameras()):
        info = ctypes.create_string_buffer(1024)    # bigger than ASI_CAMERA_INFO
        if asi.ASIGetCameraProperty(info, i):
            continue
        name = info.value.decode()    # char Name[64], then int CameraID
        camera_id = ctypes.c_int.from_buffer(info, 64).value
        serial = ctypes.create_string_buffer(8)
        error = asi.ASIOpenCamera(camera_id)
        if not error:
            error = asi.ASIGetSerialNumber(camera_id, serial)
            asi.ASICloseCamera(camera_id)
        if error not in (0, NO_SERIAL):
            print(f"Cannot open {name} (error {error}). Close anyloop, "
                  "reconnect the camera and try again.", file=sys.stderr)
            continue
        cameras.append((name, None if error else serial.raw.hex(), i))

    unnumbered = [name for name, serial, _ in cameras if not serial]
    for name, serial, i in cameras:
        if serial:
            print(f"{name} (serial {serial})")
        elif unnumbered.count(name) > 1:
            print(f"{name} (no serial, number {i})")
        else:
            print(f"{name} (no serial)")


if __name__ == "__main__":
    main()
