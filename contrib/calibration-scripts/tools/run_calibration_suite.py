#!/usr/bin/env python3
"""Run an Anyloop calibration-suite manifest and combine its PDF reports.

`bash calibrate.sh` at the top of the repo is the easy way to start this.

THIS MOVES THE MIRROR. However the suite ends -- finished, failed, or stopped --
it parks the mirror at 0 V, because the DAC otherwise holds its last voltage.
Nothing is saved to a steering profile until every measurement has passed.
"""

import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import re
import statistics

sys.dont_write_bytecode = True    # these run as root; leave no root-owned cache
import host    # noqa: E402


ROOT = host.ROOT
TRACKERS = ("anyloop:center_of_mass", "anyloop:fit_com")
FRAME = ("width", "height")
# With the frame size, the camera settings that decide how old a frame is when
# the mirror moves.
CAMERA_TIMING = ("exposure", "bandwidth", "high_speed")


class Stopped(SystemExit):
    """The person running the calibration asked it to stop."""


class Runner:
    """Runs the suite's commands so that they can always be stopped."""

    def __init__(self, stop_file=None, progress=False):
        self.stop_file, self.progress = stop_file, progress
        self.stopping = False
        self.drove = False    # has anything written to the DAC yet?

    def catch_signals(self):
        for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(number, lambda *_: setattr(self, "stopping", True))

    def step(self, percent, message):
        print(f"@@ {percent} {message}" if self.progress else f"== {message}",
              flush=True)

    def check(self):
        if self.stop_file and self.stop_file.exists():
            self.stopping = True
        if self.stopping:
            raise Stopped("Calibration stopped. Nothing was saved.")

    def run(self, command, check=True, **options):
        self.check()
        # Its own process group, so that a stop reaches everything it started
        # (find_roi.py runs anyloop too) and nothing else.
        process = subprocess.Popen(command, cwd=ROOT, start_new_session=True,
                                   **options)
        try:
            while True:
                try:
                    process.wait(timeout=0.1)
                    break
                except subprocess.TimeoutExpired:
                    self.check()
        except BaseException:
            for number, seconds in ((signal.SIGINT, 10), (signal.SIGKILL, 5)):
                try:
                    os.killpg(process.pid, number)
                    process.wait(timeout=seconds)
                    break
                except ProcessLookupError:
                    process.wait()
                    break
                except subprocess.TimeoutExpired:
                    continue
            raise
        if check and process.returncode:
            raise SystemExit(f"this step failed (code {process.returncode}): "
                             f"{' '.join(map(str, command))}")
        return process.returncode

    def anyloop(self, command, **options):
        """Run anyloop on the config at the end of the command."""
        config = host.write_temporary(
            json.loads(Path(command[-1]).read_text(encoding="utf-8")))
        try:
            return self.run([*command[:-1], str(config)], **options)
        finally:
            config.unlink(missing_ok=True)

    def park_at_end(self, command):
        """Return the mirror to 0 V. Not interruptible."""
        for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(number, signal.SIG_IGN)
        config = host.write_temporary(
            json.loads(Path(command[-1]).read_text(encoding="utf-8")))
        try:
            done = subprocess.run([*command[:-1], str(config)], cwd=ROOT,
                                  start_new_session=True, timeout=30)
            parked = done.returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            parked = False
        finally:
            config.unlink(missing_ok=True)
        if parked:
            print("[park] the mirror is parked at 0 V", flush=True)
        else:
            print("WARNING: the mirror could NOT be parked. The DAC may still "
                  "be holding its last voltage. Turn off its power.", flush=True)


def write_config(path, config, tag):
    """Replace a config in one step, keeping its owner and permissions."""
    old = path.stat()
    temporary = path.with_name(f".{path.name}.{tag}.tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        json.dump(config, stream, indent="\t", ensure_ascii=False)
        stream.write("\n")
    os.chmod(temporary, old.st_mode & 0o777)
    if os.geteuid() == 0:
        os.chown(temporary, old.st_uid, old.st_gid)
    os.replace(temporary, path)


def root_path(value):
    path = Path(value)
    return path if path.is_absolute() else ROOT / path


def load_manifest(path):
    with path.open(encoding="utf-8") as stream:
        manifest = json.load(stream)
    runs = manifest.get("runs")
    if not isinstance(runs, list) or not runs:
        raise ValueError("manifest needs a non-empty 'runs' array")
    for index, run in enumerate(runs):
        if not isinstance(run, dict) or not all(
                isinstance(run.get(key), str) and run[key]
                for key in ("name", "config", "pdf")):
            raise ValueError(
                f"runs[{index}] needs non-empty name, config and pdf strings")
        amplitudes = run.get("prbs_amplitudes")
        if amplitudes is not None:
            if not isinstance(amplitudes, list) or len(amplitudes) < 1 \
                    or not all(isinstance(value, (int, float)) and value != 0
                               for value in amplitudes):
                raise ValueError(
                    f"runs[{index}].prbs_amplitudes needs at least one "
                    "nonzero numbers")
            spread = run.get("max_delay_spread_frames")
            if not isinstance(spread, (int, float)) or spread <= 0:
                raise ValueError(
                    f"runs[{index}] with prbs_amplitudes needs a positive "
                    "max_delay_spread_frames")
    args = manifest.get("anyloop_args", [])
    if not isinstance(args, list) or not all(isinstance(arg, str) for arg in args):
        raise ValueError("'anyloop_args' must be an array of strings")
    if not isinstance(manifest.get("output_file"), str):
        raise ValueError("manifest needs an 'output_file' string")
    roi = manifest.get("roi_refresh")
    if not isinstance(roi, dict):
        raise ValueError("manifest needs an 'roi_refresh' object")
    if not all(isinstance(roi.get(key), str) and roi[key]
               for key in ("park_config", "script", "reference_config")):
        raise ValueError(
            "roi_refresh needs park_config, script and reference_config strings")
    if not isinstance(roi.get("settle_seconds"), (int, float)) \
            or roi["settle_seconds"] < 0:
        raise ValueError("roi_refresh.settle_seconds must be non-negative")
    if "probe_gain" in roi and not isinstance(roi["probe_gain"], (int, float)):
        raise ValueError("roi_refresh.probe_gain must be numeric")
    if not isinstance(roi.get("max_attempts", 3), int) \
            or roi.get("max_attempts", 3) < 1:
        raise ValueError("roi_refresh.max_attempts must be a positive integer")
    configs = roi.get("configs")
    if not isinstance(configs, list) or not configs \
            or not all(isinstance(value, str) and value for value in configs):
        raise ValueError("roi_refresh.configs must be a non-empty string array")
    before_runs = roi.get("before_runs", [])
    if not isinstance(before_runs, list) \
            or not all(isinstance(value, int) and value >= 0
                       for value in before_runs):
        raise ValueError("roi_refresh.before_runs must be an array of "
                         "non-negative run indexes")
    if any(value > len(runs) for value in before_runs):
        raise ValueError("roi_refresh.before_runs cannot exceed the number "
                         "of runs")
    survey = manifest.get("com_survey")
    if not isinstance(survey, dict):
        raise ValueError("manifest needs a 'com_survey' object")
    if not all(isinstance(survey.get(key), str) and survey[key]
               for key in ("config", "capture", "analyzer", "result")):
        raise ValueError(
            "com_survey needs config, capture, analyzer and result strings")
    if not isinstance(survey.get("fs_hz"), (int, float)) \
            or survey["fs_hz"] <= 0:
        raise ValueError("com_survey.fs_hz must be positive")
    targets = survey.get("apply_to")
    if not isinstance(targets, list) or not targets \
            or not all(isinstance(value, str) and value for value in targets):
        raise ValueError("com_survey.apply_to must be a non-empty string array")
    camera_targets = survey.get("camera_apply_to")
    if not isinstance(camera_targets, list) or not camera_targets \
            or not all(isinstance(value, str) and value
                       for value in camera_targets):
        raise ValueError(
            "com_survey.camera_apply_to must be a non-empty string array")
    if not isinstance(survey.get("max_exposure_us"), (int, float)) \
            or survey["max_exposure_us"] <= 0:
        raise ValueError("com_survey.max_exposure_us must be positive")
    if not isinstance(survey.get("pwm_hz"), (int, float)) \
            or survey["pwm_hz"] < 0:
        raise ValueError("com_survey.pwm_hz must be non-negative")
    if not isinstance(survey.get("pwm_duty"), (int, float)) \
            or not 0 < survey["pwm_duty"] <= 1:
        raise ValueError("com_survey.pwm_duty must be in (0, 1]")
    update = manifest.get("update_run")
    if update is not None:
        required = ("config", "source_config", "x_gain_run", "y_gain_run",
                    "x_delay_run", "y_delay_run")
        if not isinstance(update, dict) or not all(
                isinstance(update.get(key), str) and update[key]
                for key in required):
            raise ValueError(
                "update_run needs config plus x/y gain and delay run names")
        names = {run["name"] for run in runs}
        for key in ("x_gain_run", "y_gain_run",
                    "x_delay_run", "y_delay_run"):
            if update[key] not in names:
                raise ValueError(f"update_run.{key} names no configured run")
        shared = update.get("shared_configs", [])
        if not isinstance(shared, list) or not all(
                isinstance(value, str) and value for value in shared):
            raise ValueError("update_run.shared_configs must be a string array")
    return manifest


def tracker_device(config):
    matches = [device for device in config.get("pipeline", [])
               if device.get("uri") in TRACKERS]
    if len(matches) != 1:
        raise SystemExit("configuration needs exactly one tracker "
                         f"(center_of_mass or fit_com), found {len(matches)}")
    return matches[0]


def tracker_of(paths):
    """The one tracker that all these configs use."""
    kinds = {tracker_device(json.loads(path.read_text(encoding="utf-8")))["uri"]
             for path in paths}
    if len(kinds) != 1:
        raise SystemExit("the calibration configs do not all use the same tracker")
    return kinds.pop()


def survey_problem(result, tracker, max_rejected_fraction):
    """Why this survey does not allow a drive test, or None if it does.

    The survey program judges the beam with fit_com. Its verdict on fit_com
    itself only matters to a profile that uses fit_com. What center_of_mass
    needs is the beam inside the frame, not saturated, and present in enough
    of the frames.
    """
    if result.get("beam_clipped") is not False:
        return "the beam reaches the edge of the camera frame"
    saturated = result.get("saturation_fraction")
    if not isinstance(saturated, (int, float)) or saturated > 1e-3:
        return ("the beam is too bright and saturates the camera even at the lowest "
                "gain it could use. Reduce the light, or the exposure in the profile")
    rejected = result.get("fit_rejected_fraction")
    if not isinstance(rejected, (int, float)) or rejected > max_rejected_fraction:
        return (f"no usable beam in {rejected!r} of the frames "
                f"(limit {max_rejected_fraction})")
    if tracker == "anyloop:fit_com" and result.get("recommendation") != "fit_com":
        return "fit_com does not track this beam reliably"
    return None


def apply_survey(result_path, target_paths, max_rejected_fraction=0.25):
    result = json.loads(result_path.read_text(encoding="utf-8"))
    tracker = tracker_of(target_paths)
    problem = survey_problem(result, tracker, max_rejected_fraction)
    if problem:
        raise SystemExit(f"Beam check failed: {problem}. No "
                         "test drive was made.")
    if tracker == "anyloop:center_of_mass":
        print("[COM survey] beam is good for center_of_mass, which sets its own "
              "threshold and window when it starts", flush=True)
        return
    suggested = result.get("fit_com")
    if not isinstance(suggested, dict):
        raise SystemExit("COM survey omitted fit_com parameters")
    # Preserve estimator choice and compute policy. Acceptance, PWM and
    # reacquisition gates are measured by the survey and intentionally apply.
    preserve = {
        "max_iter", "max_us", "moment_output", "fit_gaussian",
        "fit_slope", "robust_k", "robust_iter", "row_time",
    }
    for path in target_paths:
        config = json.loads(path.read_text(encoding="utf-8"))
        device = tracker_device(config)
        old_params = device.get("params", {})
        new_params = {key: value for key, value in old_params.items()
                      if key.startswith("_")}
        new_params.update(suggested)
        for key in preserve:
            if key in old_params:
                new_params[key] = old_params[key]
        device["params"] = new_params
        write_config(path, config, "com-survey")
        print(f"[COM survey] applied fit_com to {path}", flush=True)


def camera_device(config):
    matches = [device for device in config.get("pipeline", [])
               if "asi_source" in device.get("uri", "")]
    if len(matches) != 1:
        raise SystemExit(
            f"configuration needs exactly one asi_source, found {len(matches)}")
    return matches[0]


def read_camera_settings(path):
    with path.open(encoding="utf-8") as stream:
        config = json.load(stream)
    params = camera_device(config).get("params", {})
    exposure, gain = params.get("exposure"), params.get("gain")
    if not isinstance(exposure, (int, float)) or exposure <= 0 \
            or not isinstance(gain, (int, float)):
        raise SystemExit(f"{path} needs numeric exposure > 0 and gain")
    return exposure, gain


def measured_camera_fs(log_path, fallback):
    """The settled camera rate from a capture log, or the manifest's reference.

    asi_source reports its rate every 2000 frames, so a short capture has none.
    That only affects the survey's own jitter figures: the rate saved to the
    steering profiles is measured by the delay tests.
    """
    text = log_path.read_text(encoding="utf-8", errors="replace")
    rates = [float(value) for value in
             re.findall(r"camera ([0-9]+(?:\.[0-9]+)?) Hz", text)]
    if len(rates) < 3:
        return fallback
    # The first report includes camera startup; the median of the rest rejects
    # occasional host-side stalls.
    measured = statistics.median(rates[1:])
    print(f"[COM survey] measured camera rate {measured:g} Hz", flush=True)
    return measured


def match_operating_point(run_path, target_paths):
    """Calibrate with the exact camera and tracker settings steering will use."""
    run = json.loads(run_path.read_text(encoding="utf-8"))
    camera = camera_device(run).get("params", {})
    for path in target_paths:
        config = json.loads(path.read_text(encoding="utf-8"))
        before = json.dumps(config)
        params = camera_device(config).setdefault("params", {})
        for key in (*FRAME, *CAMERA_TIMING, "gain", "start_x", "start_y"):
            if key in camera:
                params[key] = camera[key]
        if any(device.get("uri") in TRACKERS for device in config["pipeline"]):
            source, target = tracker_device(run), tracker_device(config)
            target["uri"] = source["uri"]
            copy_settings(source, target)
        if json.dumps(config) != before:
            write_config(path, config, "operating-point")
            print(f"[operating point] {path.name} now matches {run_path.name}",
                  flush=True)


def place_tests(paths, placement):
    """Give the test configs the beam's mirror voltage and frame size."""
    for path in paths:
        config = json.loads(path.read_text(encoding="utf-8"))
        camera_device(config)["params"].update(
            width=placement["frame"], height=placement["frame"])
        for device in config["pipeline"]:
            if device.get("uri") == "anyloop:parport_dac":
                host.hold_at(device["params"], placement["volts"])
        write_config(path, config, "placement")


def copy_settings(source, target):
    """Give target the settings of source, but keep its own comments."""
    params = {key: value for key, value in target.get("params", {}).items()
              if key.startswith("_")}
    params.update({key: value for key, value in source.get("params", {}).items()
                   if not key.startswith("_")})
    target["params"] = params


def apply_camera(result_path, target_paths, lock_exposure=False):
    with result_path.open(encoding="utf-8") as stream:
        result = json.load(stream)
    suggested = result.get("camera")
    if not isinstance(suggested, dict) \
            or not all(isinstance(suggested.get(key), (int, float))
                       for key in ("exposure", "gain")):
        raise SystemExit("COM survey omitted camera exposure/gain suggestion")
    changed = False
    for path in target_paths:
        with path.open(encoding="utf-8") as stream:
            config = json.load(stream)
        params = camera_device(config).setdefault("params", {})
        old = (params.get("exposure"), params.get("gain"))
        new = (old[0] if lock_exposure else round(suggested["exposure"]),
               round(suggested["gain"]))
        if old == new:
            continue
        params["exposure"], params["gain"] = new
        write_config(path, config, "com-camera")
        print(f"[COM survey] camera {old} -> {new} in {path}", flush=True)
        changed = True
    return changed


def test_variant(config_path, pdf_path, amplitude=None):
    """One drive test as a temporary config. The caller deletes it."""
    config = json.loads(config_path.read_text(encoding="utf-8"))
    for device in config.get("pipeline", []):
        # A gain test can write its result straight into a profile. The suite
        # saves everything together at the end, or nothing.
        if device.get("uri") == "anyloop:gain_test":
            device.get("params", {}).pop("write_config", None)
        # The beams share test configs, so name each report after its own beam.
        if device.get("uri") in ("anyloop:gain_test", "anyloop:prbs_test"):
            device.setdefault("params", {})["output_file"] = str(pdf_path)
    if amplitude is not None:
        matches = [device for device in config.get("pipeline", [])
                   if device.get("uri") == "anyloop:prbs_test"]
        if len(matches) != 1:
            raise SystemExit(
                f"{config_path} needs exactly one prbs_test device, "
                f"found {len(matches)}")
        params = matches[0].setdefault("params", {})
        params["amplitude"] = amplitude
    fd, name = tempfile.mkstemp(prefix=".test-", suffix=".json", dir=host.STAGING)
    with os.fdopen(fd, "w", encoding="utf-8") as stream:
        json.dump(config, stream, indent="\t")
        stream.write("\n")
    return Path(name)


def read_prbs_delay(pdf_path):
    dat_path = pdf_path.with_suffix(".dat")
    if not dat_path.is_file():
        raise SystemExit(f"PRBS run did not create {dat_path}")
    text = dat_path.read_text(encoding="utf-8")
    quality = re.search(r"^# quality (PASS|FAIL)(?:: (.*))?$", text,
                        re.MULTILINE)
    if not quality or quality.group(1) != "PASS":
        reason = quality.group(2) if quality else "missing quality verdict"
        raise SystemExit(f"{dat_path.name} is not a valid delay: {reason}")
    match = re.search(
        r"^# recommended_delay ([+-]?[0-9.]+) fr source \S+$", text,
        re.MULTILINE)
    if not match:
        raise SystemExit(f"{dat_path.name} has no recommended delay")
    rate = re.search(r"^# fs_measured ([0-9.]+) ", text, re.MULTILINE)
    if not rate or float(rate.group(1)) <= 0:
        raise SystemExit(f"{dat_path.name} has no measured loop rate")
    return float(match.group(1)), float(rate.group(1))


def read_gain(pdf_path):
    """Read the validated local gain, WITH ITS SIGN.

    A negative gain is a normal result: which way the beam moves for a positive
    voltage depends on how the camera, mirror and DAC are mounted and wired.
    set_directions() turns the sign into the DAC scale that steering needs.
    """
    dat_path = pdf_path.with_suffix(".dat")
    if not dat_path.is_file():
        raise SystemExit(f"gain run did not create {dat_path}")
    text = dat_path.read_text(encoding="utf-8")
    match = re.search(
        r"^# fit slope ([+-]?[0-9.eE+-]+) \+/- ([0-9.eE+-]+) "
        r"intercept [+-]?[0-9.eE+-]+ R2 ([0-9.eE+-]+)",
        text, re.MULTILINE)
    if not match:
        raise SystemExit(f"{dat_path.name} has no usable gain fit")
    full_gain, full_error, r2 = map(float, match.groups())
    small = re.search(
        r"^# small_signal \|cmd-bias\|<=[0-9.eE+-]+: slope "
        r"([+-]?[0-9.eE+-]+) \+/- ([0-9.eE+-]+) over ([0-9]+) levels$",
        text, re.MULTILINE)
    if not small:
        raise SystemExit(
            f"{dat_path.name} has no small-signal gain fit; refusing to "
            "install a full-range average into the controller")
    gain, error = map(float, small.groups()[:2])
    levels = int(small.group(3))
    if gain == 0.0 or full_gain * gain <= 0.0:
        raise SystemExit(f"{dat_path.name} cannot tell which way the mirror moves "
                         f"(gains {gain:g} and {full_gain:g})")
    if r2 < 0.90:
        raise SystemExit(f"{dat_path.name} gain R2 {r2:.4f} < 0.90")
    if levels < 5:
        raise SystemExit(
            f"{dat_path.name} small-signal fit has only {levels} levels")
    if error > 0.15 * abs(gain):
        raise SystemExit(
            f"{dat_path.name} local-gain uncertainty {error:g} exceeds 15%")
    disagreement = abs(gain - full_gain) / abs(gain)
    if disagreement > 0.25:
        raise SystemExit(
            f"{dat_path.name} local gain {gain:g} and full-span gain "
            f"{full_gain:g} differ by {100.0*disagreement:.1f}%; this is "
            "too nonlinear to update the controller safely")
    return gain


def dac_device(config, name):
    matches = [device for device in config.get("pipeline", [])
               if device.get("uri") == "anyloop:parport_dac"]
    if len(matches) != 1:
        raise SystemExit(f"{name} needs exactly one parport_dac device")
    return matches[0].setdefault("params", {})


def set_directions(config, name, gain_configs, gains):
    """Point each DAC axis the way fsp needs. Returns the new [y, x] scale.

    fsp corrects with u = -disturbance / K and K > 0, so a positive command must
    move the beam in the positive direction. With the wrong sign the loop pushes
    the beam AWAY from centre until it hits the voltage limit. gains are the
    measured [x, y] slopes at the scale each gain test used.
    """
    params = dac_device(config, name)
    scale = list(params.get("scale", [1, 1]))
    index = params.get("index", [0, 1])
    for element, gain, test in ((1, gains[0], gain_configs[0]),
                                (0, gains[1], gain_configs[1])):
        tested = dac_device(test, "the gain test")
        if tested.get("channel") != params.get("channel") or tested.get("index") != index:
            raise SystemExit(f"{name} and the gain tests use different DAC channels")
        channel = index.index(element)    # which output carries this axis
        direction = tested["scale"][channel] * gain
        scale[channel] = abs(scale[channel]) * (1 if direction > 0 else -1)
    if any(value == 0 for value in scale):
        raise SystemExit(f"{name} has a DAC scale of 0, so it cannot steer")
    params["scale"] = scale
    return scale


def resize_frame(config, name, size):
    """Give a profile a new frame size, keeping its K physically the same.

    K is the beam's movement as a fraction of half the frame, so the same
    movement is a larger K in a smaller frame.
    """
    camera = camera_device(config).setdefault("params", {})
    axes = fsp_device(config, name)
    for key, axis in (("width", "x"), ("height", "y")):
        old = camera.get(key)
        if isinstance(old, int) and "K" in axes.get(axis, {}):
            axes[axis]["K"] = round(axes[axis]["K"] * (old - 1) / (size[key] - 1), 6)
        camera[key] = size[key]


def fsp_device(config, name):
    matches = [device for device in config.get("pipeline", [])
               if device.get("uri") == "anyloop:fsp"]
    if len(matches) != 1:
        raise SystemExit(f"{name} needs exactly one fsp device")
    return matches[0].setdefault("params", {})


def install_plant(config, name, source, gains, delays, fs_hz):
    """Put the measured numbers into one steering profile. Returns what changed.

    K holds for any frame size once it is converted. The delay also depends on
    the camera timing, so it only goes to profiles with the same settings, and
    those take the calibrated frame size too.
    """
    params = fsp_device(config, name)
    axes = {axis: params.setdefault(axis, {}) for axis in ("x", "y")}
    camera = camera_device(config).get("params", {})
    reference = camera_device(source).get("params", {})
    same_timing = all(camera.get(key) == reference.get(key) for key in CAMERA_TIMING)
    if gains and delays and same_timing:
        resize_frame(config, name, {key: reference[key] for key in FRAME})
    changed = []
    if gains:
        for axis, gain, key in (("x", gains[0], "width"), ("y", gains[1], "height")):
            axes[axis]["K"] = round(
                abs(gain) * (reference[key] - 1) / (camera[key] - 1), 6)
        changed.append("gain")
    if delays and same_timing and all(camera.get(key) == reference.get(key)
                                      for key in FRAME):
        for target, value in ((params, delays[0]), (axes["x"], None),
                              (axes["y"], delays[1])):
            for key in ("delay", "delay_frac", "delay_auto_bias", "delay_ident_ms"):
                target.pop(key, None)
            if value is None:
                continue    # x uses the global delay
            if value < 1:
                raise SystemExit(f"a delay of {value:.3f} frames is not believable")
            target["delay"] = int(value)
            target["delay_frac"] = round(value - int(value), 6)
        params["fs"] = round(fs_hz, 2)
        params["gap_trip"] = round(1.5 / fs_hz, 6)    # one missed frame trips it
        changed.append("delay")
    if changed:
        parts = []
        if "gain" in changed:
            parts.append(f"Kx={axes['x']['K']:g}, Ky={axes['y']['K']:g}")
        if "delay" in changed:
            parts.append(f"delay x={delays[0]:.3f}, y={delays[1]:.3f} frames "
                         f"at {fs_hz:.2f} Hz")
        params["_calibration"] = (f"Measured by run_calibration_suite on "
                                  f"{time.strftime('%Y-%m-%d %H:%M')}: "
                                  + "; ".join(parts) + ".")
    return changed


def save_profiles(update, gain_paths, gains, delays, fs_hz, volts):
    """Save an accepted calibration. Every profile is checked before any is written."""
    source = json.loads(root_path(update["source_config"]).read_text(encoding="utf-8"))
    main_path = root_path(update["config"])
    paths = [main_path]
    paths += [path for path in map(root_path, update.get("shared_configs", []))
              if path.resolve() != main_path.resolve()]
    ready = []
    for path in paths:
        config = json.loads(path.read_text(encoding="utf-8"))
        if path is main_path:
            # The frame, camera gain and crop the calibration settled on.
            resize_frame(config, path.name, {
                key: camera_device(source)["params"][key] for key in FRAME})
            copy_settings(camera_device(source), camera_device(config))
            if tracker_device(config)["uri"] == tracker_device(source)["uri"]:
                copy_settings(tracker_device(source), tracker_device(config))
        changed = install_plant(config, path.name, source, gains, delays, fs_hz)
        if gains:
            # The direction is physical: it is the same for every profile.
            before = list(dac_device(config, path.name).get("scale", [1, 1]))
            scale = set_directions(config, path.name, [
                json.loads(test.read_text(encoding="utf-8")) for test in gain_paths], gains)
            # So is the voltage that steering works around: 0 V unless --center
            # had to bring the beam onto the camera.
            host.hold_at(dac_device(config, path.name), volts)
            changed.append(f"start at {volts} V")
            changed.append("direction" if scale == before
                           else f"direction (REVERSED: DAC scale {before} -> {scale})")
        ready.append((path, config, changed))
    for path, config, changed in ready:
        if changed:
            write_config(path, config, "calibration")
        missing = host.uncalibrated(config)
        print(f"[saved] {path.name}: {', '.join(changed) or 'nothing'}"
              + (f" (still needs its own {', '.join(missing)})" if missing else ""),
              flush=True)


def hardware_summary():
    """Lines saying which DAC, PCIe card and camera this bench has.

    The run configs leave these out: choose_dac.sh, choose_pcie.sh and
    choose_camera.sh save them, and the drivers read them from there.
    """
    def setting(filename, key):
        try:
            value = json.loads((ROOT / filename).read_text(encoding="utf-8"))
        except FileNotFoundError:
            return "not saved on this bench (see the run configs)"
        return str(value.get(key, "none"))

    commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                            capture_output=True, text=True).stdout.strip()
    return [
        f"Camera: {setting('camera.json', 'camera_name')}",
        f"Camera serial number: {setting('camera.json', 'camera_serial')}",
        f"PCIe card: {setting('pcie.json', 'pci')}",
        f"DAC board: {setting('dac.json', 'board')}",
        f"DAC reference: {setting('dac.json', 'reference')}",
        f"Calibration started: {time.strftime('%Y-%m-%d %H:%M')}",
        f"Anyloop commit: {commit or 'unknown'}",
    ]


def write_hardware_page(path, lines):
    from matplotlib.figure import Figure
    page = Figure(figsize=(8.5, 11))
    page.text(0.1, 0.9, "Calibration hardware", fontsize=18)
    page.text(0.1, 0.87, "\n".join(lines), fontsize=12, va="top",
              linespacing=1.8)
    page.savefig(path, format="pdf")


def main():
    host.STAGING.mkdir(parents=True, exist_ok=True)
    parser = argparse.ArgumentParser(
        description="Run gain/delay calibrations and combine their PDFs")
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--dry-run", action="store_true",
                        help="validate and print commands without driving hardware")
    parser.add_argument("--com-only", action="store_true",
                        help="refresh ROI and validate/apply fit_com parameters, "
                             "then stop before actuator calibration runs")
    parser.add_argument("--skip-gain", action="store_true",
                        help="skip gain tests and preserve existing K values")
    parser.add_argument("--skip-delay", action="store_true",
                        help="skip delay tests and preserve existing delays")
    parser.add_argument("--center", action="store_true",
                        help="search for the beam with the mirror and hold the voltage "
                             "that puts it on the camera, instead of starting at 0 V")
    parser.add_argument("--stop-file", type=Path,
                        help="stop safely as soon as this file exists")
    parser.add_argument("--progress", action="store_true",
                        help="print progress lines for the setup wizard")
    opts = parser.parse_args()
    runner = Runner(opts.stop_file, opts.progress)

    manifest_path = opts.manifest.resolve()
    manifest = load_manifest(manifest_path)
    opts.skip_gain = opts.skip_gain or bool(manifest.get("skip_gain", False))
    opts.skip_delay = opts.skip_delay or bool(manifest.get("skip_delay", False))
    anyloop = host.ANYLOOP
    anyloop_args = manifest.get("anyloop_args", [])
    output = root_path(manifest["output_file"])
    pdfunite = shutil.which("pdfunite")

    # Every shipped calibration pipeline uses parport_dac's direct MMIO BAR
    # mapping. Fail before the first park command with an actionable message;
    # otherwise parport_dac reports EPERM and subprocess.check=True obscures
    # the cause under a Python CalledProcessError traceback.
    if not opts.dry_run and os.geteuid() != 0:
        flags = []
        if opts.com_only:
            flags.append("--com-only")
        if opts.skip_gain:
            flags.append("--skip-gain")
        if opts.skip_delay:
            flags.append("--skip-delay")
        if opts.center:
            flags.append("--center")
        command = " ".join([
            "sudo", "chrt", "-f", "80", "taskset", "-c", "2",
            sys.executable, str(Path(__file__).resolve()),
            str(manifest_path), *flags,
        ])
        raise SystemExit(
            "Calibration requires root because parport_dac uses the MMIO "
            "backend (CAP_SYS_RAWIO). Re-run as:\n\n  " + command)

    if not anyloop.is_file():
        raise SystemExit(f"Anyloop executable not found: {anyloop}")
    if not pdfunite:
        raise SystemExit("pdfunite is required to create the combined report")

    roi = manifest["roi_refresh"]
    park_config = root_path(roi["park_config"])
    roi_script = root_path(roi["script"])
    roi_reference = root_path(roi["reference_config"])
    roi_configs = [root_path(value) for value in roi["configs"]]
    for path in [park_config, roi_script, roi_reference, *roi_configs]:
        if not path.is_file():
            raise SystemExit(f"ROI refresh input not found: {path}")
    hardware = hardware_summary()
    print("[hardware] " + "\n[hardware] ".join(hardware), flush=True)
    hardware_pdf = ROOT / "data/calibration/run_staging/hardware.pdf"
    if not opts.dry_run:
        write_hardware_page(hardware_pdf, hardware)    # first page of the report
        host.give_back(hardware_pdf)

    park_command = [str(anyloop), *anyloop_args, str(park_config)]
    roi_command = [
        sys.executable, str(roi_script),
        "--settle", str(roi["settle_seconds"]),
        "--ref-config", str(roi_reference), "--write",
    ]
    if "probe_gain" in roi:
        roi_command.extend(["--gain", str(roi["probe_gain"])])
    for config in roi_configs:
        roi_command.extend(["--config", str(config)])
    if not opts.dry_run:
        runner.catch_signals()
    try:
        return calibrate(opts, manifest, runner, output, pdfunite, hardware_pdf,
                         anyloop, anyloop_args, roi_command)
    finally:
        if runner.drove:
            runner.park_at_end(park_command)
        for folder in (host.STAGING, ROOT / "data" / "calibration", ROOT / "data"):
            for path in [folder, *(folder.iterdir() if folder == host.STAGING else [])]:
                host.give_back(path)


def calibrate(opts, manifest, runner, output, pdfunite, hardware_pdf,
              anyloop, anyloop_args, roi_command):
    roi = manifest["roi_refresh"]
    # Where find_beam.py puts the mirror. Every test works around this voltage.
    placement = {"volts": [0.0, 0.0], "frame": None}

    def refresh_roi(reason):
        volts = placement["volts"]
        park_command = [str(anyloop), *anyloop_args, str(
            host.PARK if opts.dry_run else host.write_park(volts))]
        print(f"[hold mirror at {volts} V: {reason}] {' '.join(park_command)}",
              flush=True)
        print(f"[refresh ROI: {reason}] {' '.join(roi_command)}", flush=True)
        if not opts.dry_run:
            runner.drove = True
            runner.anyloop(park_command)
            for attempt in range(roi.get("max_attempts", 3)):
                if runner.run(roi_command, check=False) == 0:
                    break
                if attempt + 1 < roi.get("max_attempts", 3):
                    print(f"[refresh ROI] probe attempt {attempt + 1} "
                          "did not find a coherent beam; retrying", flush=True)
            else:
                raise SystemExit(
                    f"ROI probe failed {roi.get('max_attempts', 3)} times")

    # Index zero is the initial refresh before the COM survey. Additional
    # indexes let long suites re-check a walking beam between drive tests;
    # len(runs) gives a final refresh immediately before steering is started.
    refresh_before_runs = set(roi.get("before_runs", [0, len(manifest["runs"])]))
    survey = manifest["com_survey"]
    survey_config = root_path(survey["config"])
    survey_capture = root_path(survey["capture"])
    survey_analyzer = root_path(survey["analyzer"])
    survey_result = root_path(survey["result"])
    survey_targets = [root_path(value) for value in survey["apply_to"]]
    camera_targets = [root_path(value)
                      for value in survey["camera_apply_to"]]
    for path in [survey_config, survey_analyzer, *survey_targets,
                 *camera_targets]:
        if not path.is_file():
            raise SystemExit(f"COM survey input not found: {path}")
    if manifest.get("update_run") and not opts.dry_run:
        match_operating_point(root_path(manifest["update_run"]["config"]),
                              camera_targets)
    max_rejected = survey.get("max_rejected_fraction", 0.25)
    tracker = tracker_of(survey_targets)
    runner.step(3, "Finding the beam")
    capture_command = [str(anyloop), *anyloop_args, str(survey_config)]
    exposure, gain = read_camera_settings(survey_config)
    find_output = host.STAGING / "find_beam.json"
    find_command = [
        sys.executable, str(Path(__file__).resolve().parent / "find_beam.py"),
        "--exposure", str(round(exposure)),
        "--gain", str(round(roi.get("probe_gain", gain))), "--output", str(find_output),
        *(["--center"] if opts.center else [])]
    if opts.skip_gain or opts.skip_delay:
        # What is not measured again only holds for the frame it was measured in.
        size = camera_device(json.loads(survey_config.read_text(encoding="utf-8")))[
            "params"]["width"]
        find_command += ["--frame", str(size)]
    print(f"[find beam] {' '.join(find_command)}", flush=True)
    if not opts.dry_run:
        find_output.unlink(missing_ok=True)
        runner.drove = True
        if runner.run(find_command, check=False):
            try:
                reason = json.loads(find_output.read_text(encoding="utf-8"))["error"]
            except (OSError, ValueError, KeyError):
                reason = "see the lines above"
            raise SystemExit(f"Could not place the beam: {reason}. Nothing was saved.")
        placement.update(json.loads(find_output.read_text(encoding="utf-8")))
        place_tests(dict.fromkeys(map(root_path, roi["configs"])), placement)
    refresh_roi("before COM survey")
    runner.step(14, "Checking the beam")
    measured_fs = float(survey["fs_hz"])
    analyze_command = [
        str(survey_analyzer), str(survey_capture),
        "--fs", str(survey["fs_hz"]),
        "--exposure-us", str(exposure),
        "--max-exposure-us", str(survey["max_exposure_us"]),
        "--gain", str(gain), "--json", str(survey_result),
        "--pwm-hz", str(survey["pwm_hz"]),
        "--pwm-duty", str(survey["pwm_duty"]),
    ]
    print(f"[COM survey capture] {' '.join(capture_command)}", flush=True)
    print(f"[COM survey analyze] {' '.join(analyze_command)}", flush=True)
    if not opts.dry_run:
        # If the first survey changes exposure/gain, capture once more so the
        # tracker recommendation and gates describe the settings the sweep
        # will actually use. Never proceed from an unvalidated camera change.
        attempts = 6    # the gain moves at most 30 per capture: 100 to 0, then a check
        for attempt in range(attempts):
            survey_capture.unlink(missing_ok=True)    # else file_sink keeps them all
            capture_log = ROOT / "data/calibration/run_staging/com_survey_capture.log"
            with capture_log.open("w", encoding="utf-8") as stream:
                runner.anyloop(capture_command, stdout=stream,
                               stderr=subprocess.STDOUT)
            exposure, gain = read_camera_settings(survey_config)
            measured_fs = measured_camera_fs(capture_log, survey["fs_hz"])
            analyze_command = [
                str(survey_analyzer), str(survey_capture),
                "--fs", str(measured_fs),
                "--exposure-us", str(exposure),
                "--max-exposure-us", str(survey["max_exposure_us"]),
                "--gain", str(gain), "--json", str(survey_result),
                "--pwm-hz", str(survey["pwm_hz"]),
                "--pwm-duty", str(survey["pwm_duty"]),
            ]
            analyzer_log = ROOT / "data/calibration/run_staging/com_survey_analyzer.log"
            with analyzer_log.open("w", encoding="utf-8") as stream:
                runner.run(analyze_command, stderr=stream)
            with survey_result.open(encoding="utf-8") as stream:
                survey_values = json.load(stream)
            # Do not chase a brightness target after a pass; camera changes
            # are reserved for a failed check (darkness or saturation), then
            # validated by the next capture.
            changed = False
            if survey_problem(survey_values, tracker, max_rejected):
                changed = apply_camera(
                    survey_result, camera_targets,
                    survey.get("lock_exposure", False))
            if not changed:
                break
            if attempt < attempts - 1:
                print("[COM survey] camera settings changed; recapturing "
                      "before the sweeps", flush=True)
        else:
            raise SystemExit(
                f"the camera gain did not settle after {attempts} captures. No "
                "test drive was made.")
        apply_survey(survey_result, survey_targets, max_rejected)

    if opts.com_only:
        print("[COM survey] beam check complete; actuator "
              "calibrations were not run", flush=True)
        return 0

    inputs = []
    run_results = {}
    selected_runs = []
    update_names = manifest.get("update_run", {})
    gain_names = {update_names.get("x_gain_run"),
                  update_names.get("y_gain_run")}
    delay_names = {update_names.get("x_delay_run"),
                   update_names.get("y_delay_run")}
    for run in manifest["runs"]:
        if opts.skip_gain and run["name"] in gain_names:
            print(f"[{run['name']}] skipped by --skip-gain", flush=True)
            continue
        if opts.skip_delay and run["name"] in delay_names:
            print(f"[{run['name']}] skipped by --skip-delay", flush=True)
            continue
        selected_runs.append(run)
    rates = []
    tests_done, tests = 0, sum(len(run.get("prbs_amplitudes") or [None])
                               for run in selected_runs)
    for run_index, run in enumerate(selected_runs):
        if roi.get("before_each_run", False) or (
                run_index in refresh_before_runs and run_index != 0):
            refresh_roi(f"before run {run_index + 1}: {run['name']}")
        config = root_path(run["config"])
        pdf = root_path(run["pdf"])
        if not config.is_file():
            raise SystemExit(f"configuration not found: {config}")
        amplitudes = run.get("prbs_amplitudes")
        variants = [(None, pdf)]
        temporary_configs = []
        if amplitudes:
            variants = []
            for amplitude in amplitudes:
                tag = f"{abs(amplitude):g}".replace(".", "p")
                if amplitude < 0:
                    tag = "m" + tag
                variant_pdf = pdf.with_name(f"{pdf.stem}_a{tag}{pdf.suffix}")
                variants.append((amplitude, variant_pdf))
        delays = []
        try:
            for variant_index, (amplitude, run_pdf) in enumerate(variants):
                label = run["name"] if amplitude is None \
                    else f"{run['name']} amplitude {amplitude:g}"
                if roi.get("before_each_variant", False) and (
                        not roi.get("before_each_run", False)
                        or variant_index > 0):
                    refresh_roi(f"before {label}")
                runner.step(20 + 70 * tests_done // tests, f"Measuring: {label}")
                tests_done += 1
                # Build amplitude variants only after the ROI refresh, so the
                # temporary config includes the newly written crop instead of
                # retaining the position from before the refresh.
                run_config = config
                if not opts.dry_run:
                    run_config = test_variant(config, run_pdf, amplitude)
                    temporary_configs.append(run_config)
                command = [str(anyloop), *anyloop_args, str(run_config)]
                print(f"[{label}] {' '.join(command)}", flush=True)
                inputs.append(run_pdf)
                if opts.dry_run:
                    continue
                # anyloop writes the report only if the result passes its own
                # quality checks. A vibrating beam can spoil one delay test, so
                # repeat it with a stronger signal before giving up.
                for strength in ((1, 1.5, 2) if amplitude is not None else (1,)):
                    if strength > 1:
                        print(f"[{label}] the result was not clear enough; repeating "
                              f"at {strength * amplitude:g} V", flush=True)
                        run_config = test_variant(config, run_pdf, strength * amplitude)
                        temporary_configs.append(run_config)
                        command = [*command[:-1], str(run_config)]
                    before = (run_pdf.stat().st_mtime_ns if run_pdf.exists() else None)
                    runner.anyloop(command)
                    if run_pdf.is_file() and run_pdf.stat().st_mtime_ns != before:
                        break
                else:
                    raise SystemExit(
                        f"{label}: no clear result, so nothing was saved. The beam may "
                        "vibrate, flicker or be too dim; the lines above say why")
                if amplitudes:
                    delay, rate = read_prbs_delay(run_pdf)
                    delays.append((amplitude, delay))
                    rates.append(rate)
                elif any(device.get("uri") == "anyloop:gain_test"
                         for device in json.loads(
                             run_config.read_text(encoding="utf-8"))
                         .get("pipeline", [])):
                    run_results[run["name"]] = read_gain(run_pdf)
        finally:
            for temporary_config in temporary_configs:
                temporary_config.unlink(missing_ok=True)
        if delays:
            values = [value for _, value in delays]
            spread = max(values) - min(values)
            limit = run["max_delay_spread_frames"]
            summary = ", ".join(f"{amp:g} -> {value:.3f} fr"
                                for amp, value in delays)
            print(f"[{run['name']} consistency] {summary}; "
                  f"spread {spread:.3f} fr", flush=True)
            if spread > limit:
                raise SystemExit(
                    f"{run['name']} delay changes by {spread:.3f} frames "
                    f"across amplitudes (limit {limit:.3f}); tracking or "
                    "plant dynamics are amplitude-dependent")
            run_results[run["name"]] = statistics.median(values)

    update = manifest.get("update_run")
    if update and not opts.dry_run:
        gains = delays = None
        if not opts.skip_gain:
            gains = [run_results[update[key]] for key in ("x_gain_run", "y_gain_run")]
        if not opts.skip_delay:
            delays = [run_results[update[key]] for key in ("x_delay_run", "y_delay_run")]
        fs_hz = statistics.median(rates) if rates else None
        if rates and max(rates) - min(rates) > 0.03 * fs_hz:
            raise SystemExit(
                f"the loop rate changed during the tests ({min(rates):.0f} to "
                f"{max(rates):.0f} Hz), so the delay cannot be trusted")
        runner.check()
        runner.step(93, "Saving the results")
        configs = {run["name"]: root_path(run["config"]) for run in manifest["runs"]}
        save_profiles(update, [configs[update[key]] for key in ("x_gain_run", "y_gain_run")],
                      gains, delays, fs_hz, placement["volts"])

    if not inputs:
        print("[combine] no actuator reports requested", flush=True)
        return 0
    print(f"[combine] {output}", flush=True)
    if opts.dry_run:
        return 0

    output.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary_name = tempfile.mkstemp(
        prefix=f".{output.stem}.", suffix=".pdf", dir=output.parent)
    os.close(fd)
    temporary = Path(temporary_name)
    temporary.unlink()
    try:
        subprocess.run([pdfunite, str(hardware_pdf), *(str(pdf) for pdf in inputs),
                        str(temporary)],
                       cwd=ROOT, check=True)
        os.replace(temporary, output)
        for report in (output, *inputs, *(pdf.with_suffix(".dat") for pdf in inputs),
                       *(pdf.with_name(f"{pdf.stem}_traces.dat") for pdf in inputs)):
            if report.exists():
                host.give_back(report)
    finally:
        temporary.unlink(missing_ok=True)
    print(f"combined calibration report written to {output}")
    runner.step(100, "Calibrated")
    return 0


if __name__ == "__main__":
    sys.exit(main())
