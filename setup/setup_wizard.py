#!/usr/bin/env python3
"""The setup window. Start it with:  bash setup/setup_aylp_fsm.sh

This file is only the window. setup_aylp_fsm.sh does the work: the wizard runs
it with --install and then --calibrate, and follows the log it writes.
"""
import json
import os
import re
import shlex
import subprocess
import sys
import tempfile
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import font as tkfont
from tkinter import filedialog, messagebox, ttk

ROOT = Path(__file__).resolve().parents[1]
ENGINE = ROOT / "setup" / "setup_aylp_fsm.sh"
MAIN_REPO = "github.com/bnl-lab4/anyloop"
NONE = "None connected"
DACS = {"2-channel (dual DAC81401 board)": "2channel",
        "4-channel (DAC81404 EVM)": "4channel"}
BEAMS = {"Continuous, always on  (DC, 0.2 ms exposure)": "dc",
         "1000 Hz, 20% on  (1 ms exposure)": "1000hz_20pct",
         "100 Hz, 80% on": "100hz_80pct",
         "1 Hz, 20% on  (set the beam to continuous first)": "1hz_20pct"}
BOARDS = {"dual_dac81401": "2channel", "dac81404": "4channel"}

BLUE, DARK, PALE = "#0b5cad", "#083f78", "#cfe2f5"
WHITE, GREY, LINE = "#ffffff", "#f0f0f0", "#d0d0d0"
TEXT, MUTED, RED = "#1f1f1f", "#5f5f5f", "#b3261e"
STEPS = ["Welcome", "Anyloop", "Hardware", "Install", "Calibrate", "Finish"]


def make_style(root):
    for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont"):
        tkfont.nametofont(name, root).configure(size=10)
    family = tkfont.nametofont("TkDefaultFont", root).actual("family")
    style = ttk.Style(root)
    style.theme_use("clam")
    style.configure(".", background=WHITE, foreground=TEXT)
    style.configure("Footer.TFrame", background=GREY)
    style.configure("Title.TLabel", font=(family, 16, "bold"), foreground=DARK)
    style.configure("Muted.TLabel", foreground=MUTED)
    style.configure("Error.TLabel", foreground=RED)
    style.configure("Bold.TLabel", font=(family, 10, "bold"))
    style.configure("TButton", padding=(14, 5), background="#e6e6e6")
    style.configure("Main.TButton", background=BLUE, foreground=WHITE)
    style.map("Main.TButton",
              background=[("disabled", "#b8c7d6"), ("active", DARK)],
              foreground=[("disabled", WHITE)])
    style.configure("Horizontal.TProgressbar", background=BLUE,
                    troughcolor="#e4e4e4", bordercolor=LINE, thickness=18)
    style.map("TCombobox", fieldbackground=[("readonly", WHITE)])
    for name in ("TCheckbutton", "TRadiobutton"):
        style.map(name, background=[("active", WHITE)])
    return family


def read_json(name):
    try:
        return json.loads((ROOT / name).read_text())
    except (OSError, ValueError):
        return {}


def is_fork(folder):
    """The FSL bench fork already has the FSM devices built in."""
    return (folder / "devices/fsp.c").exists()


def problem_with(folder):
    """Why the plugin cannot use this anyloop source folder, or "" if it can."""
    try:
        meson = (folder / "meson.build").read_text(errors="replace")
        library = "".join(file.read_text(errors="replace")
                          for file in (folder / "libaylp").glob("*.c"))
    except OSError:
        meson = library = ""
    if not meson or not library:
        return "This is not an anyloop source folder."
    if is_fork(folder):
        return ("This anyloop already has the FSM devices built in, so it does not need "
                "the plugin. Choose another one, or download the main one.")
    # functions the plugin takes from anyloop that older versions lack
    if any(name not in library for name in ("aylp_type_from_string", "task_enqueue")):
        return "This anyloop is too old for the plugin."
    missing = [name for name in re.findall(r"^\s*'((?:libaylp|devices)/[^']+\.c)'", meson, re.M)
               if not (folder / name).exists()]
    if missing:
        return f"This anyloop cannot be built: {missing[0]} is missing."
    return ""


def find_anyloops():
    home, near = Path.home(), ROOT.parent
    places = [near / "anyloop", near / "anyloop-main", home / "anyloop",
              home / "aylp-fsm-system/anyloop", home / "git/anyloop"]
    return [str(place) for place in dict.fromkeys(places) if not problem_with(place)]


def find_hardware():
    """Return (cards, cameras, warning)."""
    try:
        cards = subprocess.run(["lspci", "-Dd", "::0701"], capture_output=True,
                               text=True, timeout=20).stdout.splitlines()
        usb = subprocess.run(["lsusb", "-d", "03c3:"], capture_output=True,    # 03c3 = ZWO
                             text=True, timeout=20).stdout.splitlines()
        return cards, [line.split(" ", 6)[-1] for line in usb], ""
    except (OSError, subprocess.TimeoutExpired) as error:
        return [], [], f"Could not look for hardware: {error}"


class Wizard(tk.Tk):
    def __init__(self):
        super().__init__(className="FSM Plugin Setup")
        self.title("FSM Plugin Setup")
        self.configure(bg=WHITE)
        self.family = make_style(self)
        self.finished = False
        self.busy = False
        self.stop = None    # the file that stops the work in progress, if it can be
        self.calibrated = False
        self.choice = {}
        self.found = find_anyloops()
        given = [str(Path(a).expanduser().resolve()) for a in sys.argv[1:2]]
        self.source = tk.StringVar(self, "use" if given or self.found else "download")
        self.folder = tk.StringVar(self, (given + self.found + [""])[0])
        self.temp = tempfile.TemporaryDirectory(prefix="aylp-fsm-setup-")
        logs = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache") / "anyloop"
        logs.mkdir(parents=True, exist_ok=True)
        self.log = logs / time.strftime("fsm-setup-%Y%m%d-%H%M%S.log")
        self.log.touch()

        width, height = 760, 500
        x = (self.winfo_screenwidth() - width) // 2
        y = (self.winfo_screenheight() - height) // 3
        self.geometry(f"{width}x{height}+{max(x, 0)}+{max(y, 0)}")
        self.minsize(width, height)

        side = tk.Frame(self, bg=BLUE, width=190)
        side.pack(side="left", fill="y")
        side.pack_propagate(False)
        tk.Label(side, text="anyloop", bg=BLUE, fg=WHITE,
                 font=(self.family, 22, "bold")).pack(anchor="w", padx=20, pady=(26, 0))
        tk.Label(side, text="Fast steering mirror\nplugin", bg=BLUE, fg=PALE,
                 justify="left").pack(anchor="w", padx=20, pady=(2, 28))
        self.steps = []
        for name in STEPS:
            label = tk.Label(side, bg=BLUE, anchor="w", padx=20, pady=7)
            label.pack(fill="x")
            self.steps.append(label)

        footer = ttk.Frame(self, style="Footer.TFrame", padding=(16, 12))
        footer.pack(side="bottom", fill="x")
        tk.Frame(self, bg=LINE, height=1).pack(side="bottom", fill="x")
        self.cancel = ttk.Button(footer, text="Cancel", command=self.on_cancel)
        self.cancel.pack(side="right", padx=(12, 0))
        self.next = ttk.Button(footer, text="Next >", style="Main.TButton")
        self.next.pack(side="right", padx=(6, 0))
        self.back = ttk.Button(footer, text="< Back")
        self.back.pack(side="right")

        self.body = ttk.Frame(self, padding=(28, 24, 28, 12))
        self.body.pack(fill="both", expand=True)
        self.protocol("WM_DELETE_WINDOW", self.on_cancel)
        self.bind("<Return>", lambda _: self.next.invoke())
        self.bind("<Escape>", lambda _: self.on_cancel())
        self.welcome()

    # ---- Page helpers ----
    def page(self, step, title, text, next_=None, back=None, next_text="Next >"):
        for child in self.body.winfo_children():
            child.destroy()
        for i, label in enumerate(self.steps):
            mark = "\u2713" if i < step else "\u203a" if i == step else " "
            label.configure(text=f"{mark}  {STEPS[i]}", bg=DARK if i == step else BLUE,
                            fg=WHITE if i <= step else PALE)
        ttk.Label(self.body, text=title, style="Title.TLabel").pack(anchor="w")
        if text:
            self.text(text, pady=(8, 14))
        self.next.configure(text=next_text, command=next_ or (lambda: None),
                            state="normal" if next_ else "disabled")
        self.back.configure(command=back or (lambda: None),
                            state="normal" if back else "disabled")
        self.cancel.configure(
            text="Stop" if self.stop else "Cancel",
            state="disabled" if self.finished or (self.busy and not self.stop) else "normal")

    def text(self, text, style="TLabel", pady=(0, 6), parent=None):
        label = ttk.Label(parent or self.body, text=text, style=style,
                          wraplength=500, justify="left")
        label.pack(anchor="w", pady=pady)
        return label

    def on_cancel(self):
        if self.finished:
            self.destroy()
        elif self.stop:
            self.stop.touch()
            self.cancel.configure(state="disabled")
            self.status.configure(text="Stopping, and parking the mirror at 0 V...")
        elif self.busy:
            messagebox.showinfo("FSM Plugin Setup", "Setup is working. Stopping now could "
                                "leave software half installed, so please wait.", parent=self)
        elif messagebox.askyesno("Cancel setup", "Setup is not finished.\n\n"
                                 "Do you want to exit?", default="no", parent=self):
            self.destroy()

    # ---- Pages ----
    def welcome(self):
        self.page(0, "Welcome to FSM Plugin Setup",
                  "This wizard adds the fast steering mirror plugin to anyloop, "
                  "along with the ZWO camera plugin, and tests them.", self.anyloop)
        self.text("Before you continue", "Bold.TLabel")
        self.text("\u2022  Close anyloop if it is running.\n"
                  "\u2022  Connect the PCIe card and camera you want to use.\n"
                  "\u2022  Make sure this computer is online.")
        self.text("The mirror will not move unless you choose to calibrate at the end.",
                  "Muted.TLabel", (10, 0))
        self.text("Click Next to continue.", pady=(18, 0))

    def anyloop(self):
        self.page(1, "Choose your anyloop", "The plugin is installed alongside anyloop.",
                  self.check_anyloop, self.welcome)
        ttk.Radiobutton(self.body, text="Use the anyloop already on this computer",
                        variable=self.source, value="use").pack(anchor="w")
        row = ttk.Frame(self.body)
        row.pack(fill="x", padx=(24, 0), pady=(4, 2))
        ttk.Button(row, text="Browse...", command=self.browse).pack(side="right", padx=(8, 0))
        box = ttk.Combobox(row, textvariable=self.folder, values=self.found)
        box.pack(side="left", fill="x", expand=True, ipady=3)
        for event in ("<<ComboboxSelected>>", "<Key>"):
            box.bind(event, lambda _: self.source.set("use"))
        ttk.Label(self.body, style="Muted.TLabel", wraplength=480, text=(
            "Its source folder. Setup only reads it and builds a separate copy."
            if self.found else "No suitable one was found. Choose its source folder if you have one.")
                  ).pack(anchor="w", padx=(24, 0), pady=(0, 16))
        ttk.Radiobutton(self.body, text="Download anyloop from the main repo",
                        variable=self.source, value="download").pack(anchor="w")
        ttk.Label(self.body, style="Muted.TLabel", wraplength=480, justify="left",
                  text=f"From {MAIN_REPO}, into {ROOT.parent}.").pack(
            anchor="w", padx=(24, 0), pady=(4, 0))

    def browse(self):
        folder = filedialog.askdirectory(parent=self, title="Choose the anyloop source folder",
                                         initialdir=self.folder.get() or str(Path.home()))
        if folder:
            self.folder.set(folder)
            self.source.set("use")

    def check_anyloop(self):
        if self.source.get() == "use":
            folder = Path(self.folder.get().strip()).expanduser()
            problem = (problem_with(folder) if self.folder.get().strip()
                       else "Choose the anyloop source folder.")
            if problem:
                messagebox.showwarning("FSM Plugin Setup", problem, parent=self)
                return
            self.folder.set(str(folder.resolve()))
        self.hardware()

    def hardware(self):
        self.page(2, "Choose your hardware",
                  "Select the hardware connected to this bench.", self.install,
                  self.anyloop, "Install")
        form = ttk.Frame(self.body)
        form.pack(fill="x")
        form.columnconfigure(1, weight=1)
        self.boxes = {}
        for row, (key, label) in enumerate((("card", "PCIe card"), ("dac", "DAC board"))):
            ttk.Label(form, text=label).grid(row=row, column=0, sticky="w", pady=7, padx=(0, 14))
            box = ttk.Combobox(form, state="readonly")
            box.grid(row=row, column=1, sticky="ew", pady=7)
            box.bind("<<ComboboxSelected>>", lambda _: self.check_hardware())
            self.boxes[key] = box
        self.boxes["dac"]["values"] = list(DACS)
        saved = self.choice.get("dac") or BOARDS.get(read_json("dac.json").get("board"))
        for label, value in DACS.items():
            if value == saved:
                self.boxes["dac"].set(label)
        self.hint = self.text("", "Muted.TLabel", (8, 0))
        self.camera = self.text("", pady=(8, 0))
        self.warning = self.text("", "Error.TLabel", (6, 6))
        self.refresh = ttk.Button(self.body, text="Refresh", command=self.look)
        self.refresh.pack(anchor="w", pady=(4, 0))
        self.look()

    def look(self):
        self.refresh.configure(state="disabled", text="Looking...")
        self.next.configure(state="disabled")
        result = []
        thread = threading.Thread(target=lambda: result.append(find_hardware()), daemon=True)
        thread.start()

        def wait():
            if thread.is_alive():
                self.after(100, wait)
            else:
                self.show_hardware(*(result or [([], [], "Could not look for hardware.")])[0])
        wait()

    def show_hardware(self, cards, cameras, warning):
        saved = read_json("pcie.json").get("pci")
        box = self.boxes["card"]
        box["values"] = cards or [NONE]
        match = [card for card in cards if saved and saved in card]
        if box.get() not in box["values"]:
            box.set(NONE if not cards else match[0] if match
                    else cards[0] if len(cards) == 1 else "")
        self.camera.configure(text=f"Camera found:  {', '.join(cameras) or 'none'}")
        self.warning.configure(text=warning)
        self.refresh.configure(state="normal", text="Refresh")
        self.check_hardware()

    def check_hardware(self):
        values = {key: box.get() for key, box in self.boxes.items()}
        hints = []
        if DACS.get(values["dac"]) == "2channel":
            hints.append("This board is set up for an external voltage reference, "
                         "so jumper JP8 must be fitted.")
        if NONE in values.values():
            hints.append("Connect missing hardware and click Refresh, "
                         "or continue and choose it later.")
        self.hint.configure(text="\n".join(hints))
        ready = all(values.values()) and str(self.refresh["state"]) == "normal"
        self.next.configure(state="normal" if ready else "disabled")

    def install(self):
        values = {key: box.get() for key, box in self.boxes.items()}
        self.choice = {"card": "" if values["card"] == NONE else values["card"],
                       "dac": DACS[values["dac"]]}
        source = self.folder.get() if self.source.get() == "use" else "download"
        self.work(3, "Installing the FSM plugin",
                  ["--install", source, self.choice["card"], self.choice["dac"]],
                  self.calibration, self.hardware)

    def calibration(self):
        self.stop = None
        self.page(4, "Calibrate steering", "Steering stays off until it is calibrated on this "
                  "bench. This finds the beam, then measures how far the mirror moves per "
                  "volt and the delay of the loop.", self.finish)
        missing = [name for name, value in (("PCIe card", self.choice["card"]),
                                            ("camera", read_json("camera.json"))) if not value]
        now = tk.BooleanVar(self, False)
        ttk.Radiobutton(self.body, text="Later", variable=now, value=False,
                        command=lambda: update()).pack(anchor="w")
        ttk.Radiobutton(self.body, text="Calibrate now (this moves the mirror)", variable=now,
                        value=True, command=lambda: update(),
                        state="disabled" if missing else "normal").pack(anchor="w", pady=(4, 6))
        form = ttk.Frame(self.body, padding=(24, 0, 0, 0))
        form.pack(fill="x")
        row = ttk.Frame(form)
        row.pack(fill="x", pady=(0, 8))
        ttk.Label(row, text="Beam").pack(side="left", padx=(0, 14))
        beam = ttk.Combobox(row, state="readonly", values=list(BEAMS))
        beam.bind("<<ComboboxSelected>>", lambda _: update())
        beam.pack(side="left", fill="x", expand=True)
        center = tk.BooleanVar(self, False)
        ttk.Checkbutton(form, text="Search for the beam (if it is off the camera, or cut off by "
                        "its edge)", variable=center, command=lambda: search()).pack(
            anchor="w", pady=(0, 8))
        checks = []
        for text in ("I have checked the DAC voltages.",
                     "The laser is on.",
                     "It is safe for the mirror to move, up to 1 V each way."):
            checks.append(tk.BooleanVar(self, False))
            ttk.Checkbutton(form, text=text, variable=checks[-1],
                            command=lambda: update()).pack(anchor="w", pady=2)
        if missing:
            note = f"To calibrate now, setup needs a {' and a '.join(missing)}."
        else:
            note = ("Takes about 10 minutes. You can stop it at any time, and it "
                    "always parks the mirror at 0 V at the end.")
        self.text(note, "Muted.TLabel", (10, 0))
        widgets = [box for box in form.winfo_children() if isinstance(box, ttk.Checkbutton)]

        def start():
            self.calibrate(BEAMS[beam.get()], center.get())

        def search():
            checks[-1].set(False)    # the distance changed, so ask again
            update()

        def update():
            beam.configure(state="readonly" if now.get() else "disabled")
            widgets[-1].configure(text="It is safe for the mirror to move, up to " + (
                "10 V each way." if center.get() else "1 V each way."))
            for box in widgets:
                box.configure(state="normal" if now.get() else "disabled")
            ready = not now.get() or (beam.get() and all(check.get() for check in checks))
            self.next.configure(text="Start" if now.get() else "Next >",
                                command=start if now.get() else self.finish,
                                state="normal" if ready else "disabled")
        self.calibration_form = (now, beam, checks, update, center)
        update()

    def calibrate(self, beam, center=False):
        self.stop = Path(self.temp.name) / "stop"
        self.stop.unlink(missing_ok=True)

        def done():
            self.stop = None
            self.calibrated = True
            self.finish()
        self.work(4, "Calibrating", ["--calibrate", beam, "--wizard", str(self.stop)]
                  + (["--center"] if center else []),
                  done, self.calibration)

    def finish(self):
        self.finished = True
        self.page(5, "Setup is complete", "The FSM plugin was installed and passed its tests.",
                  self.destroy, next_text="Finish")
        self.back.configure(state="disabled")
        dac = next(label for label, value in DACS.items() if value == self.choice["dac"])
        for name, value in (("PCIe card", self.choice["card"].split(" ")[0]),
                            ("DAC board", dac),
                            ("Start anyloop with", ROOT / "run-anyloop.sh")):
            self.text(f"{name}:  {value or 'not chosen yet'}", pady=(0, 3))
        for line in self.log.read_text(errors="replace").splitlines():
            if line.startswith("WARNING: the DAC"):    # not the build tools' own
                self.text(line, "Error.TLabel", (8, 0))
        self.text(f"Calibration:  {'done' if self.calibrated else 'not done yet, so steering is off'}",
                  pady=(0, 3))
        self.text("Before you steer", "Bold.TLabel", (14, 4))
        if self.calibrated:
            self.text("The report is in " + str(ROOT) + ". Check it before you steer, and "
                      "calibrate again if the beam, camera or DAC changes.")
        else:
            self.text(f"1.  Check the DAC voltages.\n2.  Calibrate:  bash {ROOT}/calibrate.sh")

    def failed(self, step, reason, retry):
        calibrating = step == 4
        self.page(step, "Calibration did not finish" if calibrating else "Setup could not finish",
                  "", retry, None if calibrating else self.anyloop, next_text="Try again")
        if calibrating:
            self.text("Anyloop is installed. Only the calibration is missing, and you can "
                      "also do it later.", pady=(12, 0))
        self.text(reason, "Error.TLabel", (12, 12))
        self.text("The full details are in this log:", pady=(0, 2))
        self.text(str(self.log), "Muted.TLabel")
        ttk.Button(self.body, text="Show details", command=self.show_log).pack(
            anchor="w", pady=(10, 0))

    def show_log(self):
        window = tk.Toplevel(self)
        window.title("Setup details")
        window.geometry("760x420")
        bar = ttk.Scrollbar(window)
        bar.pack(side="right", fill="y")
        text = tk.Text(window, font="TkFixedFont", wrap="word", yscrollcommand=bar.set)
        text.pack(fill="both", expand=True)
        bar.configure(command=text.yview)
        text.insert("end", self.log.read_text(errors="replace"))
        text.see("end")
        text.configure(state="disabled")

    # ---- Running setup_anyloop.sh ----
    def work(self, step, title, arguments, done, retry):
        self.busy = True
        self.page(step, title, "Please wait. This can take a few minutes.")
        status = self.status = self.text("Starting...", pady=(6, 6))
        bar = ttk.Progressbar(self.body, maximum=100)
        bar.pack(fill="x")
        shown = tk.BooleanVar(self, False)
        details = tk.Text(self.body, font=("TkFixedFont", 8), height=8, wrap="none",
                          bg="#fafafa", relief="solid", borderwidth=1, state="disabled")

        def toggle():
            if shown.get():
                details.pack(fill="both", expand=True, pady=(4, 0))
            else:
                details.pack_forget()
        ttk.Checkbutton(self.body, text="Show details", variable=shown,
                        command=toggle).pack(anchor="w", pady=(12, 2))

        # The work writes straight to the log file, so it carries on safely
        # even if this window dies in the middle of installing a package.
        with open(self.log, "ab") as output:
            start = output.tell()
            process = subprocess.Popen(
                ["bash", str(ENGINE), *arguments], cwd=ROOT, stdin=subprocess.DEVNULL,
                stdout=output, stderr=subprocess.STDOUT, start_new_session=True,
                env={**os.environ, "ANYLOOP_WIZARD": "1", "SUDO_ASKPASS": self.askpass()})
        reader = open(self.log, encoding="utf-8", errors="replace", newline="")
        reader.seek(start)
        state = {"rest": "", "base": 0, "reason": "", "last": "", "alert": ""}

        def follow():
            code = process.poll()    # before reading, so the last lines are not missed
            new = reader.read()
            *lines, state["rest"] = re.split(r"[\r\n]+", state["rest"] + new)
            if code is not None and state["rest"]:
                lines.append(state["rest"])
            for line in lines:
                if match := re.match(r"@@ (\d+) (.*)", line):
                    state["base"] = int(match[1])
                    bar["value"] = state["base"]
                    if not (self.stop and self.stop.exists()):
                        status.configure(text=match[2])
                elif match := re.match(r"\[(\d+)/(\d+)\] ", line):    # compiling
                    bar["value"] = state["base"] + 12 * int(match[1]) / int(match[2])
                elif line.startswith("Setup stopped: "):
                    state["reason"] = line[len("Setup stopped: "):]
                elif line.startswith("WARNING: the mirror"):
                    state["alert"] = line + "\n\n"
                if line.strip():
                    state["last"] = line.strip()
            shown_lines = [line for line in lines if line and not line.startswith("@@ ")]
            if shown_lines:
                details.configure(state="normal")
                details.insert("end", "\n".join(shown_lines) + "\n")
                details.see("end")
                details.configure(state="disabled")
            if code is None:
                self.after(150, follow)
                return
            reader.close()
            self.busy = False
            # calibrate.sh gives its reason on the last line
            reason = state["reason"] or (state["last"] if self.stop else "")
            self.stop = None
            if code == 0:
                done()
            else:
                self.failed(step, state["alert"] + (reason or f"Setup stopped (code {code})."),
                            retry)
        follow()

    def askpass(self):
        """A small program sudo runs to ask for the password in a window."""
        script = Path(self.temp.name) / "askpass"
        script.write_text("#!/bin/sh\nexec " + shlex.join(
            [sys.executable, str(Path(__file__).resolve()), "--askpass"]) + "\n")
        script.chmod(0o700)
        return str(script)


def ask_password():
    root = tk.Tk(className="FSM Plugin Setup")
    root.title("FSM Plugin Setup")
    root.configure(bg=WHITE)
    root.resizable(False, False)
    make_style(root)
    answer = []
    frame = ttk.Frame(root, padding=24)
    frame.pack()
    ttk.Label(frame, text="Permission needed", style="Title.TLabel").pack(anchor="w")
    ttk.Label(frame, text="Enter your password to let setup install software.").pack(
        anchor="w", pady=(8, 10))
    entry = ttk.Entry(frame, show="\u2022", width=42)
    entry.pack(fill="x")

    def accept(_=None):
        answer.append(entry.get())
        root.destroy()
    buttons = ttk.Frame(frame)
    buttons.pack(anchor="e", pady=(18, 0))
    ttk.Button(buttons, text="OK", style="Main.TButton", command=accept).pack(side="left", padx=6)
    ttk.Button(buttons, text="Cancel", command=root.destroy).pack(side="left")
    root.bind("<Return>", accept)
    root.bind("<Escape>", lambda _: root.destroy())
    root.eval("tk::PlaceWindow . center")
    root.attributes("-topmost", True)
    entry.focus_force()
    root.mainloop()
    if not answer:
        return 1
    print(answer[0])
    return 0


def main():
    if "--askpass" in sys.argv:
        return ask_password()
    wizard = Wizard()
    wizard.mainloop()
    wizard.temp.cleanup()
    print("Setup finished." if wizard.finished else "Setup was not finished.")
    print(f"Log: {wizard.log}")
    return 0 if wizard.finished else 1


if __name__ == "__main__":
    sys.exit(main())
