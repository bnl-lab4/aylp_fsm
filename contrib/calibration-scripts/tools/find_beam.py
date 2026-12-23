#!/usr/bin/env python3
"""Find the beam, and the frame size that contains it. THIS MOVES THE MIRROR.
The calibration suite runs it, in one of two ways:

Without --center (the default) the mirror stays at 0 V, apart from two 0.5 V
steps that measure how far it moves the beam. The beam has to be fully on the
camera. If it is a little off centre in the frame, the steering loop starts at
0 V and finds the voltage that corrects it.

With --center it also finds a voltage to work around, for a beam that is off the
camera or cut off by its edge:
  1. If the beam is not fully visible at 0 V, drive the mirror in a growing
     square spiral (anyloop:spiral_search) up to 4 V, then up to 9 V.
  2. Measure the movement per volt there, with the whole beam visible.
  3. Use the SMALLEST voltage that keeps the whole frame on the sensor. The crop
     then centres the beam exactly (find_roi.py), so any more voltage would only
     use up range that steering needs.

Writes the answer as JSON to --output. Voltages are the DAC outputs, in the order
of its channels: [channel 0, channel 1] = [y, x].
"""
import argparse
import json
import math
from pathlib import Path
import re
import subprocess
import sys
import time

import numpy as np

sys.dont_write_bytecode = True    # these run as root; leave no root-owned cache
import find_roi    # noqa: E402
import host    # noqa: E402

FRAMES = 14       # per picture; read_frames() drops the first 8
TEST_VOLTS = 1.0    # the furthest the calibration tests drive from the bias
STEP = 0.5        # volts, to measure the beam's movement
SEARCHES = (4.0, 9.0)    # volts: the DAC reaches 10, and the tests add TEST_VOLTS
TRY_CENTER = "Calibrate again with beam centring on"


def anyloop(config):
    path = host.write_temporary(config)
    try:
        done = subprocess.run([str(host.ANYLOOP), str(path)], cwd=host.ROOT, text=True,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    finally:
        path.unlink(missing_ok=True)
    if done.returncode:
        print(done.stdout, file=sys.stderr)
        sys.exit("anyloop failed while looking for the beam")
    return done.stdout


class Bench:
    def __init__(self, exposure, gain):
        self.exposure, self.gain = exposure, gain
        try:
            name = json.loads((host.ROOT / "camera.json").read_text())["camera_name"]
        except (OSError, ValueError, KeyError):
            sys.exit(f"no camera chosen. Run: bash {host.ROOT}/choose_camera.sh")
        self.sensor = find_roi.sensor_size(name)
        if self.sensor is None:
            sys.exit(f"the camera {name} is not connected")

    def look(self, volts):
        """Hold the mirror at volts and return the beam, or None."""
        if max(map(abs, volts)) > SEARCHES[-1] + 1e-9:
            sys.exit(f"refusing to drive the mirror to {volts} V")
        anyloop(host.park_config(volts))
        time.sleep(0.3)
        while True:
            image = find_roi.read_frames(find_roi.capture(
                self.exposure, self.gain, sensor=self.sensor, frames=FRAMES))
            x, y, _, found = find_roi.beam_com(image)
            # A clipped beam looks wider than it is, so turn the gain down.
            if found["valid"] and self.gain > 0 \
                    and found["background"] + found["peak_signal"] > 245:
                self.gain = max(0, self.gain - 60)
                continue
            break
        self.floor = found["background"] + 5 * found["noise"]
        text = f"{volts[0]:+.3f}, {volts[1]:+.3f} V"
        if not found["valid"]:
            print(f"[find beam] at {text}: no beam", flush=True)
            return None
        print(f"[find beam] at {text}: beam at x={x:.0f}, y={y:.0f}, "
              f"{found['span_x']}x{found['span_y']} px wide at half height", flush=True)
        return {"at": np.array([y, x]),
                "sigma": np.array([found["span_y"], found["span_x"]]) / 2.355}

    def cut_off(self, beam):
        """Is part of the beam past the edge? Then its centre and width are wrong."""
        room = 4 * beam["sigma"].max() + 5
        size = np.array(self.sensor[::-1])
        return (beam["at"] < room).any() or (beam["at"] > size - room).any()

    def spiral(self, limit):
        """Search up to limit volts. Returns the brightest [y, x] voltage, which
        is one that shows the whole beam if any does."""
        rings = max(1, round(limit))    # about 1 V apart
        print(f"[find beam] searching in a spiral, up to {limit:g} V", flush=True)
        width, height = self.sensor
        config = json.loads(Path(find_roi.PROBE_CFG).read_text())
        camera = find_roi.asi_stage(config)
        camera["params"].update(width=width, height=height, exposure=self.exposure,
                                gain=self.gain)
        dac = host.park_config([limit, limit])["pipeline"][1]
        dac["params"].update(index=[0, 1], scale=[limit, limit], offset=[0, 0])
        log = anyloop({"pipeline": [camera, {
            "uri": "anyloop:spiral_search",
            "params": {"step": 1 / rings, "radius": rings, "passes": 1, "settle_frames": 4,
                       "threshold": int(min(250, math.ceil(self.floor))), "units": "minmax"}},
            dac]})
        match = re.search(r"settled at y=([+-][0-9.]+) x=([+-][0-9.]+)", log)
        if not match:
            sys.exit("the spiral search did not finish")
        return [round(limit * float(value), 4) for value in match.groups()]


def measure_movement(bench, volts, beam):
    """How far the beam moves per volt: pixels [[y, x] by channel [0, 1]]."""
    columns = []
    for channel in (0, 1):
        # Towards 0 V first, which always stays inside the limit.
        first = -STEP if volts[channel] > 0 else STEP
        for step in (first, -first):
            moved = list(volts)
            moved[channel] += step
            if abs(moved[channel]) > SEARCHES[-1]:
                continue
            other = bench.look(moved)
            if other:
                columns.append((other["at"] - beam["at"]) / step)
                break
        else:
            sys.exit(f"lost the beam when moving DAC channel {channel}")
        if np.hypot(*columns[-1]) < 2:
            sys.exit(f"the beam does not move with DAC channel {channel}. Check that the "
                     "DAC is powered and connected to the mirror")
    movement = np.array(columns).T
    if abs(np.linalg.det(movement)) < 0.05 * np.prod(np.hypot(*movement)):
        sys.exit("both DAC channels move the beam in the same direction. Check the wiring")
    return movement


def frame_for(beam, movement):
    """The square frame, in pixels, for this beam and the test movements."""
    travel = np.abs(movement).max(axis=1) * TEST_VOLTS
    half = 1.15 * (4.5 * beam["sigma"] + travel + 10)
    return max(128, 32 * math.ceil(2 * half.max() / 32))


def settle(bench, volts, beam, movement, frame, sensor):
    """Move to the smallest voltage that keeps the whole frame on the sensor."""
    most = SEARCHES[-1]
    for attempt in range(5):
        at_zero = beam["at"] - movement @ volts
        # Aim a little inside the edge, accept anything whose frame fits.
        inside = np.minimum(frame / 2 + 40, sensor / 2)
        wanted = np.linalg.solve(movement, np.clip(at_zero, inside, sensor - inside) - at_zero)
        wanted = np.clip(wanted, -most, most)
        fits = ((beam["at"] >= frame / 2) & (beam["at"] <= sensor - frame / 2)).all()
        if np.abs(wanted - volts).max() < 0.25:
            if fits:
                return volts, beam
            if np.abs(wanted).max() >= most:
                sys.exit(f"even at {most:g} V the beam is too close to the edge of the "
                         "camera. Align it closer to the camera")
        volts = [round(float(value), 3) for value in wanted]
        beam = bench.look(volts)
        if beam is None:
            sys.exit("lost the beam while moving it onto the camera")
    sys.exit("could not settle the beam on the camera")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--exposure", type=int, required=True)
    parser.add_argument("--gain", type=int, required=True)
    parser.add_argument("--center", action="store_true",
                        help="search for the beam and find the voltage that puts it "
                             "on the camera, instead of staying at 0 V")
    parser.add_argument("--frame", type=int, help="use this frame size, do not choose one")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        place(args)
    except SystemExit as stop:    # tell the suite why
        args.output.write_text(json.dumps({"error": str(stop)}) + "\n")
        host.give_back(args.output)
        raise


def place(args):
    bench = Bench(args.exposure, args.gain)
    sensor = np.array(bench.sensor[::-1])    # [height, width]
    volts = [0.0, 0.0]
    beam = bench.look(volts)

    if not args.center:
        if beam is None:
            sys.exit("no beam on the camera at 0 V. Check that the laser is on. If the "
                     f"beam misses the camera: {TRY_CENTER}")
        if bench.cut_off(beam):
            sys.exit(f"the beam is cut off by the edge of the camera. {TRY_CENTER}")
    elif beam is None or bench.cut_off(beam):
        for limit in SEARCHES:
            volts = bench.spiral(limit)
            beam = bench.look(volts)
            if beam is not None and not bench.cut_off(beam):
                break
        else:
            sys.exit("the whole beam could not be brought onto the camera with the mirror "
                     f"anywhere within {SEARCHES[-1]:g} V. Check that the laser is on, and "
                     "align it closer to the camera")

    movement = measure_movement(bench, volts, beam)
    frame = args.frame or frame_for(beam, movement)
    if (sensor < frame).any():
        sys.exit(f"the beam needs a {frame} px frame, which does not fit on the camera")

    if not args.center:
        # The crop stops at the edge of the sensor, so the beam may sit off centre
        # in it. The tests must still keep the whole beam on the sensor.
        room = 4.5 * beam["sigma"] + np.abs(movement).max(axis=1) * TEST_VOLTS
        if (beam["at"] < room).any() or (beam["at"] > sensor - room).any():
            sys.exit("the beam is so close to the edge of the camera that the tests would "
                     f"move it off. {TRY_CENTER}")
    else:
        volts, beam = settle(bench, volts, beam, movement, frame, sensor)

    result = {"volts": [float(value) for value in volts], "frame": int(frame),
              "beam": {"x": float(beam["at"][1]), "y": float(beam["at"][0])},
              "sigma": {"x": float(beam["sigma"][1]), "y": float(beam["sigma"][0])},
              "pixels_per_volt": movement.round(3).tolist()}
    args.output.write_text(json.dumps(result, indent="\t") + "\n")
    host.give_back(args.output)
    print(f"[find beam] mirror at {volts[0]:+.3f}, {volts[1]:+.3f} V, "
          f"frame {frame}x{frame} px", flush=True)


if __name__ == "__main__":
    main()
