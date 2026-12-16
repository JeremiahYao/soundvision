"""SoundVision simulator app.

    python simulator.py          (or double-click run_simulator.bat on Windows)

* Code folder: which copy of the SoundVision code to run. Drop new code into
  that folder and press "Reload code"; no restart needed.
* Hardware tabs: camera, sensors, processing speed and alert settings.
  Defaults are the v1 build (Pi 5 + AI HAT+, Camera Module 3 Wide in portrait,
  A02YYUW, LD2450).
* Scene: pick a scenario and change the walking speed, where the object starts,
  how fast it moves.
* Play runs it live with sound. "Run all scenarios" checks every scenario with
  the current settings. "Export video" saves an MP4 for slides.
"""
from __future__ import annotations

import copy
import importlib
import queue
import sys
import threading
import time
import traceback
from pathlib import Path
from typing import Any, Dict, Optional

import tkinter as tk
from tkinter import filedialog, messagebox, ttk

APP_DIR = Path(__file__).resolve().parent.parent
VIEW_W, VIEW_H = 896, 504
SIM_OVERRIDES = {"detector": {"backend": "sim"}, "imu": {"enabled": False},
                 "buttons": {"enabled": False}, "system": {"log_alerts": False}}
PIPER_VOICE = ("https://huggingface.co/rhasspy/piper-voices/resolve/main/en/en_US/amy/medium/",
               "en_US-amy-medium.onnx")

# (tab, section, label, key, kind, choices)
FIELDS = [
    ("Camera", "Lens", "Picture (wide x tall)", "camera.resolution", "choice", ["360x640", "640x360", "720x1280"]),
    ("Camera", "Lens", "Lens diagonal view (deg)", "camera.diag_fov_deg", "float", None),
    ("Camera", "Mount", "Camera height (m)", "mount.camera_height_m", "float", None),
    ("Camera", "Mount", "Tilt down (deg)", "mount.nominal_pitch_deg", "float", None),
    ("Camera", "Mount", "User height (m)", "mount.user_height_m", "float", None),
    ("Camera", "Mount", "Chest bounce walking (deg)", "scene.bounce_deg", "float", None),
    ("Sensors", "Ultrasonic (A02YYUW)", "On", "ultrasonic.enabled", "bool", None),
    ("Sensors", "Ultrasonic (A02YYUW)", "Max range (m)", "ultrasonic.max_m", "float", None),
    ("Sensors", "Ultrasonic (A02YYUW)", "Beam half-angle (deg)", "ultrasonic.half_beam_deg", "float", None),
    ("Sensors", "Ultrasonic (A02YYUW)", "Mount angle vs camera (deg)", "ultrasonic.mount_pitch_deg", "float", None),
    ("Sensors", "Ultrasonic (A02YYUW)", "Readings per second", "spec.ultra_rate", "float", None),
    ("Sensors", "Rear radar (HLK-LD2450)", "On", "radar.enabled", "bool", None),
    ("Sensors", "Rear radar (HLK-LD2450)", "Range (m)", "radar.max_range_m", "float", None),
    ("Sensors", "Rear radar (HLK-LD2450)", "Half field of view (deg)", "spec.radar_half_fov_deg", "float", None),
    ("Sensors", "Rear radar (HLK-LD2450)", "Distance noise (cm)", "spec.radar_noise_cm", "float", None),
    ("Sensors", "Tilt sensor (MPU-6050)", "Noise (deg)", "spec.imu_noise_deg", "float", None),
    ("Processing", "Raspberry Pi + AI HAT+", "Frames per second", "spec.process_fps", "float", None),
    ("Processing", "Raspberry Pi + AI HAT+", "Detection delay (frames)", "spec.detect_latency_frames", "int", None),
    ("Processing", "Raspberry Pi + AI HAT+", "Distance mode", "depth.mode", "choice", ["geometry", "hailo"]),
    ("Processing", "Detector (YOLO)", "Detection rate, large", "spec.p_detect_large", "float", None),
    ("Processing", "Detector (YOLO)", "Detection rate, medium", "spec.p_detect_medium", "float", None),
    ("Processing", "Detector (YOLO)", "Detection rate, small", "spec.p_detect_small", "float", None),
    ("Processing", "Detector (YOLO)", "Smallest reliable box (px)", "spec.min_box_px", "float", None),
    ("Processing", "Detector (YOLO)", "Box jitter (px)", "spec.box_jitter_px", "float", None),
    ("Alerts", "When to warn", "Start beeping within (m)", "alerts.warn_distance_m", "float", None),
    ("Alerts", "When to warn", "'Stop' at time to collision (s)", "alerts.urgent_ttc_s", "float", None),
    ("Alerts", "When to warn", "'Stop' when closer than (m)", "alerts.urgent_distance_m", "float", None),
    ("Alerts", "When to warn", "Walking corridor half-width (m)", "corridor.half_width_m", "float", None),
    ("Alerts", "Speech", "Distance words", "alerts.distance_style", "choice", ["bands", "metres"]),
    ("Alerts", "Speech", "Volume (0-1)", "audio.volume", "float", None),
]

PRIORITY_COLOURS = {"URGENT": "#e0463c", "WARNING": "#e8a028", "SYSTEM": "#5a9cf5",
                    "INFO": "#4caf72", "TONE": "#888888", "BEEP": "#888888"}



def _num(v: float) -> str:
    """Show a number without a stray minus sign on zero."""
    v = float(v)
    return f"{(0.0 if v == 0 else v):g}"

class Code:
    """The SoundVision modules, imported from a chosen folder (reloadable)."""

    def __init__(self, folder: Path):
        self.folder: Optional[Path] = None
        self.load(folder)

    def load(self, folder: Path) -> None:
        folder = Path(folder).resolve()
        if not (folder / "soundvision" / "__init__.py").exists():
            raise FileNotFoundError(f"No 'soundvision' package in {folder}")
        for name in [m for m in sys.modules if m == "soundvision" or m.startswith("soundvision.")]:
            if name != __name__:
                del sys.modules[name]
        if self.folder is not None and str(self.folder) in sys.path:
            sys.path.remove(str(self.folder))
        sys.path.insert(0, str(folder))
        importlib.invalidate_caches()
        self.config = importlib.import_module("soundvision.config")
        self.sim = importlib.import_module("soundvision.sim")
        self.simsession = importlib.import_module("soundvision.simsession")
        self.viz = importlib.import_module("soundvision.viz")
        self.recording = importlib.import_module("soundvision.audio.recording")
        self.geometry = importlib.import_module("soundvision.geometry")
        self.tts = importlib.import_module("soundvision.audio.tts")
        self.folder = folder


class App:
    def __init__(self, root: tk.Tk, folder: Path):
        self.root = root
        self.code = Code(folder)
        self.vars: Dict[str, tk.Variable] = {}
        self.scene_vars: Dict[str, tk.StringVar] = {}
        self.frames: "queue.Queue" = queue.Queue(maxsize=3)
        self.messages: "queue.Queue" = queue.Queue()
        self.runner: Optional[threading.Thread] = None
        self.stop_flag = threading.Event()
        self.pause_flag = threading.Event()
        self.speech = None
        # Loads the voice and looks for a sound card (PortAudio) in the
        # background; close() waits for it (see close()).
        self._speech_thread: Optional[threading.Thread] = None
        self.photo = None
        # The repo's config.yaml: what "Reset to v1" goes back to.
        self.v1_config: Optional[Path] = APP_DIR / "config.yaml" if (APP_DIR / "config.yaml").exists() else None
        # The file the current settings are based on (changes after Load / Save).
        self.base_config: Optional[Path] = self.v1_config
        root.title("SoundVision simulator")
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        root.geometry(f"{min(1300, sw - 20)}x{min(820, sh - 80)}")
        root.minsize(1000, 640)
        self._build()
        self.reset_settings()
        self.on_scenario()
        root.after(30, self.poll)
        self.log(f"Code: {self.code.folder}", "SYSTEM")
        self.log("Press Play to run the scene live. Settings apply from the next Play.", "SYSTEM")
        self._start_speech()

    # ------------------------------------------------------------------ layout
    def _build(self) -> None:
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        main = ttk.Frame(self.root, padding=6)
        main.pack(fill="both", expand=True)
        side = ttk.Frame(main, width=380)
        side.pack(side="left", fill="y")
        side.pack_propagate(False)
        right = ttk.Frame(main)
        right.pack(side="left", fill="both", expand=True, padx=(8, 0))

        # code folder
        box = ttk.LabelFrame(side, text="Code folder", padding=6)
        box.pack(fill="x")
        self.folder_label = ttk.Label(box, text=self._short(self.code.folder), wraplength=340)
        self.folder_label.pack(anchor="w")
        row = ttk.Frame(box)
        row.pack(fill="x", pady=(4, 0))
        ttk.Button(row, text="Change...", command=self.change_folder).pack(side="left")
        ttk.Button(row, text="Reload code", command=self.reload_code).pack(side="left", padx=4)

        # scene
        box = ttk.LabelFrame(side, text="Scene", padding=6)
        box.pack(fill="x", pady=(6, 0))
        self.scenario_var = tk.StringVar()
        names = list(self.code.sim.scenarios())
        self.scenario_box = ttk.Combobox(box, textvariable=self.scenario_var, values=names,
                                         state="readonly", width=34)
        self.scenario_box.pack(fill="x")
        self.scenario_box.bind("<<ComboboxSelected>>", lambda e: self.on_scenario())
        self.scenario_var.set(names[0])
        self.desc_label = ttk.Label(box, text="", wraplength=340, foreground="#555")
        self.desc_label.pack(anchor="w", pady=(4, 4))
        self.scene_frame = ttk.Frame(box)
        self.scene_frame.pack(fill="x")

        # config buttons, pinned to the bottom so they never get pushed off
        row = ttk.Frame(side)
        row.pack(side="bottom", fill="x", pady=(6, 0))
        ttk.Button(row, text="Load config.yaml", command=self.load_yaml).pack(side="left")
        ttk.Button(row, text="Save", command=self.save_yaml).pack(side="left", padx=4)
        ttk.Button(row, text="Reset to v1", command=self.reset_settings).pack(side="left")

        # hardware tabs
        nb = ttk.Notebook(side)
        nb.pack(fill="both", expand=True, pady=(6, 0))
        tabs: Dict[str, ttk.Frame] = {}
        sections: Dict[tuple, ttk.LabelFrame] = {}
        for tab, section, label, key, kind, choices in FIELDS:
            if tab not in tabs:
                tabs[tab] = ttk.Frame(nb, padding=4)
                nb.add(tabs[tab], text=tab)
            if (tab, section) not in sections:
                lf = ttk.LabelFrame(tabs[tab], text=section, padding=4)
                lf.pack(fill="x", pady=(0, 4))
                lf.columnconfigure(0, weight=1)
                sections[(tab, section)] = lf
            lf = sections[(tab, section)]
            r = len(lf.grid_slaves(column=0))
            ttk.Label(lf, text=label).grid(row=r, column=0, sticky="w")
            if kind == "bool":
                var = tk.BooleanVar()
                ttk.Checkbutton(lf, variable=var).grid(row=r, column=1, sticky="e")
            elif kind == "choice":
                var = tk.StringVar()
                ttk.Combobox(lf, textvariable=var, values=choices, state="readonly",
                             width=10).grid(row=r, column=1, sticky="e")
            else:
                var = tk.StringVar()
                ttk.Entry(lf, textvariable=var, width=10, justify="right").grid(row=r, column=1, sticky="e")
            self.vars[key] = var

        # view
        self.canvas = tk.Canvas(right, width=VIEW_W, height=VIEW_H, bg="#12161c", highlightthickness=0)
        self.canvas.pack(anchor="nw")
        self.canvas_img = self.canvas.create_image(0, 0, anchor="nw")
        self.canvas.create_text(VIEW_W // 2, VIEW_H // 2, text="Press Play", fill="#aaa",
                                font=("TkDefaultFont", 20), tags="hint")

        # controls
        ctl = ttk.Frame(right)
        ctl.pack(fill="x", pady=(6, 4))
        ttk.Button(ctl, text="▶ Play", command=self.play).pack(side="left")
        self.pause_btn = ttk.Button(ctl, text="⏸ Pause", command=self.toggle_pause)
        self.pause_btn.pack(side="left", padx=4)
        ttk.Button(ctl, text="■ Stop", command=self.stop).pack(side="left")
        ttk.Label(ctl, text="  Speed").pack(side="left")
        self.speed_var = tk.StringVar(value="1x")
        ttk.Combobox(ctl, textvariable=self.speed_var, values=["0.25x", "0.5x", "1x", "2x", "4x"],
                     state="readonly", width=5).pack(side="left", padx=4)
        self.sound_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(ctl, text="Sound (1x only)", variable=self.sound_var).pack(side="left", padx=6)
        tools = ttk.Frame(right)
        tools.pack(fill="x", pady=(0, 6))
        ttk.Button(tools, text="Run all scenarios", command=self.run_all).pack(side="left")
        ttk.Button(tools, text="Export video...", command=self.export_video).pack(side="left", padx=4)
        ttk.Button(tools, text="Get natural voice", command=self.download_voice).pack(side="left")

        # log
        logf = ttk.Frame(right)
        logf.pack(fill="both", expand=True)
        self.logbox = tk.Text(logf, height=10, wrap="word", bg="#0f1216", fg="#d8dde3",
                              insertbackground="#d8dde3", relief="flat", font=("TkFixedFont", 10))
        sb = ttk.Scrollbar(logf, command=self.logbox.yview)
        self.logbox.configure(yscrollcommand=sb.set)
        self.logbox.pack(side="left", fill="both", expand=True)
        sb.pack(side="left", fill="y")
        for k, c in PRIORITY_COLOURS.items():
            self.logbox.tag_configure(k, foreground=c)
        self.logbox.tag_configure("PASS", foreground="#4caf72")
        self.logbox.tag_configure("FAIL", foreground="#e0463c")
        self.status = ttk.Label(self.root, text="", anchor="w", padding=(8, 2))
        self.status.pack(fill="x", side="bottom")

    @staticmethod
    def _short(p: Path) -> str:
        s = str(p)
        return s if len(s) < 60 else "..." + s[-57:]

    # ------------------------------------------------------------------ settings
    def reset_settings(self) -> None:
        """Back to the repo's config.yaml and the default hardware specs."""
        self.base_config = self.v1_config
        cfg = self.code.config.load_config(None, SIM_OVERRIDES)
        if self.v1_config is not None:
            try:
                cfg = self.code.config.load_config(str(self.v1_config), SIM_OVERRIDES)
            except Exception as exc:
                self.log(f"Could not read {self.v1_config}: {exc}", "FAIL")
        self._show_settings(cfg, self.code.sim.SimSpecs.from_config(cfg))

    def _show_settings(self, cfg, specs) -> None:
        for _, _, _, key, kind, _ in FIELDS:
            group, name = key.split(".", 1)
            if key == "camera.resolution":
                value = f"{cfg.camera.width}x{cfg.camera.height}"
            elif group == "spec":
                value = {"ultra_rate": 1.0 / specs.ultra_period_s,
                         "radar_noise_cm": specs.radar_noise_m * 100.0}.get(name, getattr(specs, name, None))
            elif group == "scene":
                value = 1.5
            else:
                value = getattr(getattr(cfg, group), name)
            var = self.vars[key]
            if kind == "bool":
                var.set(bool(value))
            elif isinstance(value, float):
                var.set(_num(value))
            else:
                var.set(str(value))

    def _read(self, key: str, kind: str):
        raw = self.vars[key].get()
        if kind == "bool":
            return bool(raw)
        if kind == "float":
            return float(str(raw).strip())
        if kind == "int":
            return int(float(str(raw).strip()))
        return raw

    def build(self):
        """Config, SimSpecs and the edited Scenario from the current settings."""
        path = str(self.base_config) if self.base_config else None
        cfg = self.code.config.load_config(path, SIM_OVERRIDES)
        specs = self.code.sim.SimSpecs.from_config(cfg)
        scene_extra = {}
        for tab, section, label, key, kind, _ in FIELDS:
            try:
                value = self._read(key, kind)
            except ValueError:
                raise ValueError(f"'{label}' ({tab} tab) must be a number")
            group, name = key.split(".", 1)
            if key == "camera.resolution":
                w, h = (int(v) for v in value.split("x"))
                cfg.camera.width, cfg.camera.height = w, h
            elif group == "spec":
                if name == "ultra_rate":
                    specs.ultra_period_s = 1.0 / max(value, 0.1)
                elif name == "radar_noise_cm":
                    specs.radar_noise_m = value / 100.0
                else:
                    setattr(specs, name, value)
            elif group == "scene":
                scene_extra[name] = value
            else:
                setattr(getattr(cfg, group), name, value)
        specs.ultra_max_m = cfg.ultrasonic.max_m
        specs.radar_range_m = cfg.radar.max_range_m
        sc = copy.deepcopy(self.code.sim.scenarios()[self.scenario_var.get()])
        sc.pitch_deg = cfg.mount.nominal_pitch_deg
        sc.bounce_deg = scene_extra.get("bounce_deg", sc.bounce_deg)
        for key, var in self.scene_vars.items():
            v = float(var.get())
            if key == "user_speed":
                sc.user_speed = v
            elif key == "duration":
                sc.duration = v
            elif key == "seed":
                pass
            elif key.startswith("obj_") and sc.objects:
                o = sc.objects[0]
                if key == "obj_forward":
                    o.forward = v
                elif key == "obj_toward":
                    o.v_forward = -v
                elif key == "obj_lateral":
                    o.lateral = v
            elif key.startswith("rear_") and sc.rear:
                r = sc.rear[0]
                if key == "rear_distance":
                    r.distance = v
                elif key == "rear_closing":
                    r.closing = v
        seed = int(float(self.scene_vars["seed"].get())) if "seed" in self.scene_vars else 1
        return cfg, specs, sc, seed

    def on_scenario(self) -> None:
        sc = self.code.sim.scenarios()[self.scenario_var.get()]
        self.desc_label.configure(text=sc.description)
        for w in self.scene_frame.winfo_children():
            w.destroy()
        self.scene_vars = {}
        rows = [("Walking speed (m/s)", "user_speed", sc.user_speed),
                ("Length (s)", "duration", sc.duration)]
        if sc.objects:
            o = sc.objects[0]
            rows += [("Object starts at (m ahead)", "obj_forward", o.forward),
                     ("Object speed toward you (m/s)", "obj_toward", -o.v_forward),
                     ("Object to the side (m, + = right)", "obj_lateral", o.lateral)]
        if sc.rear:
            r = sc.rear[0]
            rows += [("Behind you at (m)", "rear_distance", r.distance),
                     ("Closing speed from behind (m/s)", "rear_closing", r.closing)]
        rows.append(("Random seed", "seed", 1))
        self.scene_frame.columnconfigure(0, weight=1)
        for i, (label, key, value) in enumerate(rows):
            ttk.Label(self.scene_frame, text=label).grid(row=i, column=0, sticky="w")
            var = tk.StringVar(value=_num(value))
            ttk.Entry(self.scene_frame, textvariable=var, width=10, justify="right").grid(
                row=i, column=1, sticky="e")
            self.scene_vars[key] = var

    def load_yaml(self) -> None:
        path = filedialog.askopenfilename(title="Open config.yaml", initialdir=str(APP_DIR),
                                          filetypes=[("YAML", "*.yaml *.yml"), ("All files", "*.*")])
        if not path:
            return
        try:
            cfg = self.code.config.load_config(path, SIM_OVERRIDES)
        except Exception as exc:
            messagebox.showerror("Could not load", str(exc))
            return
        self.base_config = Path(path)
        self._show_settings(cfg, self.code.sim.SimSpecs.from_config(cfg))
        sim_yaml = Path(path).with_name("sim_specs.yaml")
        if sim_yaml.exists():
            self._load_sim_yaml(sim_yaml)
        self.log(f"Loaded {path}", "SYSTEM")

    def _load_sim_yaml(self, path: Path) -> None:
        try:
            import yaml
            data = yaml.safe_load(path.read_text()) or {}
            for k, v in data.items():
                key = f"spec.{k}" if not k.startswith("scene.") else k
                if key in self.vars:
                    self.vars[key].set(_num(v) if isinstance(v, float) else str(v))
        except Exception as exc:
            self.log(f"Could not read {path}: {exc}", "FAIL")

    def save_yaml(self) -> None:
        path = filedialog.asksaveasfilename(title="Save settings", initialdir=str(APP_DIR),
                                            initialfile="config_sim.yaml", defaultextension=".yaml")
        if not path:
            return
        try:
            import yaml
            device: Dict[str, Dict[str, Any]] = {}
            sim: Dict[str, Any] = {}
            for tab, section, label, key, kind, _ in FIELDS:
                value = self._read(key, kind)
                group, name = key.split(".", 1)
                if key == "camera.resolution":
                    w, h = (int(v) for v in value.split("x"))
                    device.setdefault("camera", {}).update(width=w, height=h)
                elif group in ("spec", "scene"):
                    sim[name if group == "spec" else key] = value
                else:
                    device.setdefault(group, {})[name] = value
            # Start from the file being replaced (or the current config) so the
            # settings the app doesn't show - serial ports, model paths - are kept.
            src = Path(path) if Path(path).exists() else self.base_config
            merged: Dict[str, Any] = {}
            if src is not None and Path(src).exists():
                merged = yaml.safe_load(Path(src).read_text()) or {}
            for group, values in device.items():
                if not isinstance(merged.get(group), dict):
                    merged[group] = {}
                merged[group].update(values)
            Path(path).write_text("# SoundVision settings (saved by the simulator app)\n"
                                  "# Use on the Pi: python -m soundvision --config <this file>\n"
                                  + yaml.safe_dump(merged, sort_keys=False))
            Path(path).with_name("sim_specs.yaml").write_text(
                "# Simulator-only settings\n" + yaml.safe_dump(sim, sort_keys=False))
            self.base_config = Path(path)
            self.log(f"Saved {path} and sim_specs.yaml", "SYSTEM")
        except Exception as exc:
            messagebox.showerror("Could not save", str(exc))

    # ------------------------------------------------------------------ code folder
    def change_folder(self) -> None:
        path = filedialog.askdirectory(title="Folder with the SoundVision code (contains 'soundvision')",
                                       initialdir=str(self.code.folder))
        if path:
            self._load_code(Path(path))

    def reload_code(self) -> None:
        self._load_code(self.code.folder)

    def _load_code(self, folder: Path) -> None:
        self.stop()
        try:
            self.code.load(folder)
        except Exception as exc:
            messagebox.showerror("Could not load the code", f"{exc}\n\n{traceback.format_exc(limit=3)}")
            return
        self.folder_label.configure(text=self._short(self.code.folder))
        names = list(self.code.sim.scenarios())
        self.scenario_box.configure(values=names)
        if self.scenario_var.get() not in names:
            self.scenario_var.set(names[0])
        self.on_scenario()
        self.speech = None
        self._start_speech()
        self.log(f"Loaded code from {self.code.folder}", "SYSTEM")

    # ------------------------------------------------------------------ speech
    def _make_audio(self, cfg):
        if self.speech is None:
            cfg.audio.voice_path = str(APP_DIR / cfg.audio.voice_path)
            cfg.audio.cache_dir = str(APP_DIR / cfg.audio.cache_dir)
        return self.code.recording.OfflineAudio(cfg.audio, self.code.viz.SR, speech=self.speech)

    def _start_speech(self) -> None:
        if self._speech_thread is not None and self._speech_thread.is_alive():
            self._speech_thread.join(timeout=10.0)
        self._speech_thread = threading.Thread(target=self._init_speech, name="speech-init", daemon=True)
        self._speech_thread.start()

    def close(self) -> None:
        """Stop the scene and wait for background work before the window goes.
        Python killing a thread that is inside the sound library (PortAudio
        looking for sound cards) or the speech engine at exit can crash it
        ("Segmentation fault" after the tests had passed, on CI)."""
        self.stop()
        for th in (self._speech_thread, self.runner):
            if th is not None and th.is_alive():
                th.join(timeout=10.0)
        th = getattr(self, "_prewarm_thread", None)
        if th is not None and th.is_alive():
            th.join(timeout=30.0)

    def _init_speech(self) -> None:
        cfg = self.code.config.load_config(None, SIM_OVERRIDES)
        cfg.audio.voice_path = str(APP_DIR / cfg.audio.voice_path)
        cfg.audio.cache_dir = str(APP_DIR / cfg.audio.cache_dir)
        try:
            tts = importlib.import_module("soundvision.audio.tts")
            sc = tts.SpeechCache(self.code.viz.SR, cfg.audio.voice_path, True, cfg.audio.cache_dir)
            self.speech = sc
            name = getattr(sc.backend, "name", None)
            self.messages.put(("status", f"Speech: {name or 'none (captions only)'}   |   "
                                         f"Sound output: {'yes' if _sounddevice() else 'no (pip install sounddevice)'}"))
            if sc.available:
                self._prewarm_thread = sc.prewarm(tts.common_phrases())
        except Exception as exc:
            self.messages.put(("log", (f"Speech not available: {exc}", "FAIL")))

    def download_voice(self) -> None:
        def run():
            try:
                import urllib.request
                vdir = APP_DIR / "voices"
                vdir.mkdir(exist_ok=True)
                base, name = PIPER_VOICE
                for fn in (name, name + ".json"):
                    self.messages.put(("log", (f"Downloading {fn} ...", "SYSTEM")))
                    part = vdir / (fn + ".part")
                    urllib.request.urlretrieve(base + fn, part)
                    part.replace(vdir / fn)     # only a complete file gets the real name
                try:
                    self.code.tts._piper_voice_class()
                except ImportError:
                    self.messages.put(("log", ("Voice saved. Now run: pip install piper-tts  (then restart)", "SYSTEM")))
                    return
                self.messages.put(("log", ("Natural voice installed.", "PASS")))
                self.speech = None
                self._init_speech()
            except Exception as exc:
                self.messages.put(("log", (f"Download failed: {exc}", "FAIL")))
        threading.Thread(target=run, daemon=True).start()

    # ------------------------------------------------------------------ running
    def _speed(self) -> float:
        return float(self.speed_var.get().rstrip("x"))

    def play(self) -> None:
        self.stop()
        try:
            cfg, specs, sc, seed = self.build()
        except Exception as exc:
            messagebox.showerror("Check the settings", str(exc))
            return
        self.stop_flag.clear()
        self.pause_flag.clear()
        self.pause_btn.configure(text="⏸ Pause")
        self.canvas.delete("hint")
        self.log(f"--- {sc.name}: {sc.description}", "SYSTEM")
        self.runner = threading.Thread(target=self._run_live, args=(cfg, specs, sc, seed), daemon=True)
        self.runner.start()

    def _run_live(self, cfg, specs, sc, seed) -> None:
        stream = None
        try:
            audio = self._make_audio(cfg)
            session = self.code.simsession.SimSession(sc, cfg, specs=specs, seed=seed, audio=audio)
            renderer = self.code.viz.Renderer(cfg, session.camera)
            title = self.code.viz.TITLES.get(sc.name, sc.name)
            fps = session.fps
            speed = self._speed()
            if self.sound_var.get() and speed == 1.0:
                sd = _sounddevice()
                if sd is not None:
                    try:
                        stream = sd.OutputStream(samplerate=self.code.viz.SR, channels=2, dtype="float32")
                        stream.start()
                    except Exception as exc:
                        self.messages.put(("log", (f"No sound output: {exc}", "FAIL")))
                        stream = None
            seen = 0
            t_next = time.perf_counter()
            img = None
            while not session.done and not self.stop_flag.is_set():
                if self.pause_flag.is_set():
                    time.sleep(0.05)
                    t_next = time.perf_counter()
                    continue
                frame, res = session.step()
                img = renderer.compose(session.world, session.pipe, frame, res, audio, title)
                chunk = audio.render(session.world.t, fps)
                self._push_frame(img)
                for ev in audio.events[seen:]:
                    if ev[1] not in ("TONE",):
                        self.messages.put(("log", (f"{ev[0]:6.2f}s  {ev[1]:<7} {ev[2]}", ev[1])))
                seen = len(audio.events)
                if stream is not None:
                    stream.write(chunk)          # the sound card sets the pace
                else:
                    t_next += 1.0 / (fps * speed)
                    time.sleep(max(0.0, t_next - time.perf_counter()))
            if stream is not None and not self.stop_flag.is_set():
                audio.mixer.set_beep(None, 0.0)
                for _ in range(int(1.2 * fps)):
                    stream.write(audio.render(None, fps))
            if not self.stop_flag.is_set():
                ok, missing, present = session.verdict()
                self.messages.put(("result", (sc.name, ok, missing, present, session.metrics.summary())))
            session.close()
        except Exception:
            self.messages.put(("log", (traceback.format_exc(), "FAIL")))
        finally:
            if stream is not None:
                try:
                    stream.stop()
                    stream.close()
                except Exception:
                    pass

    def _push_frame(self, img) -> None:
        try:
            self.frames.put_nowait(img)
        except queue.Full:
            try:
                self.frames.get_nowait()
            except queue.Empty:
                pass
            self.frames.put_nowait(img)

    def toggle_pause(self) -> None:
        if self.pause_flag.is_set():
            self.pause_flag.clear()
            self.pause_btn.configure(text="⏸ Pause")
        else:
            self.pause_flag.set()
            self.pause_btn.configure(text="▶ Resume")

    def stop(self) -> None:
        self.stop_flag.set()
        self.pause_flag.clear()
        if self.runner is not None and self.runner.is_alive():
            self.runner.join(timeout=2.0)
        self.runner = None

    def run_all(self) -> None:
        self.stop()
        try:
            cfg0, specs, _, _ = self.build()
        except Exception as exc:
            messagebox.showerror("Check the settings", str(exc))
            return
        # build() starts from the config.yaml the user loaded (self.base_config)
        # and adds the form's settings, so every scenario runs with those.

        def run():
            names = list(self.code.sim.scenarios())
            self.messages.put(("log", (f"=== Running {len(names)} scenarios with the current hardware "
                                       f"settings (default scene setups)", "SYSTEM")))
            passed = 0
            for name in names:
                if self.stop_flag.is_set():
                    return
                cfg = copy.deepcopy(cfg0)
                sc = copy.deepcopy(self.code.sim.scenarios()[name])
                sc.pitch_deg = cfg.mount.nominal_pitch_deg
                s = self.code.simsession.SimSession(sc, cfg, specs=copy.deepcopy(specs))
                s.run()
                ok, missing, present = s.verdict()
                passed += ok
                self.messages.put(("result", (name, ok, missing, present, s.metrics.summary())))
                s.close()
            self.messages.put(("log", (f"=== {passed}/{len(names)} passed",
                                       "PASS" if passed == len(names) else "FAIL")))
        self.stop_flag.clear()
        self.runner = threading.Thread(target=run, daemon=True)
        self.runner.start()

    def export_video(self) -> None:
        self.stop()
        try:
            cfg, specs, sc, seed = self.build()
        except Exception as exc:
            messagebox.showerror("Check the settings", str(exc))
            return
        path = filedialog.asksaveasfilename(title="Save video", initialdir=str(APP_DIR),
                                            initialfile=f"soundvision_{sc.name}.mp4",
                                            defaultextension=".mp4")
        if not path:
            return

        def run():
            try:
                viz = self.code.viz
                audio = self._make_audio(cfg)
                session = self.code.simsession.SimSession(sc, cfg, specs=specs, seed=seed, audio=audio)
                out = viz.Frames(Path(path), session.fps)
                title = viz.TITLES.get(sc.name, sc.name)
                card = viz.card([title], [sc.description])
                for _ in range(int(2.0 * session.fps)):
                    out.add(card, out.silent())
                renderer = viz.Renderer(cfg, session.camera)
                last = {"img": card}

                def each(world, pipe, frame, res, aud):
                    last["img"] = renderer.compose(world, pipe, frame, res, aud, title)
                    out.add(last["img"], aud.render(world.t, session.fps))
                self.messages.put(("log", (f"Rendering {sc.name} ...", "SYSTEM")))
                session.run(each)
                audio.mixer.set_beep(None, 0.0)
                for _ in range(int(1.2 * session.fps)):
                    out.add(last["img"], audio.render(None, session.fps))
                session.close()
                out.finish()
                note = "" if out.has_sound else " (no ffmpeg found: sound saved as a .wav beside it)"
                self.messages.put(("log", (f"Saved {path}{note}", "PASS")))
            except Exception:
                self.messages.put(("log", (traceback.format_exc(), "FAIL")))
        self.stop_flag.clear()
        self.runner = threading.Thread(target=run, daemon=True)
        self.runner.start()

    # ------------------------------------------------------------------ UI updates
    def log(self, text: str, tag: str = "SYSTEM") -> None:
        self.logbox.insert("end", text + "\n", tag)
        self.logbox.see("end")

    def poll(self) -> None:
        img = None
        while True:
            try:
                img = self.frames.get_nowait()
            except queue.Empty:
                break
        if img is not None:
            from PIL import Image, ImageTk
            pil = Image.fromarray(img).resize((VIEW_W, VIEW_H), Image.BILINEAR)
            self.photo = ImageTk.PhotoImage(pil)
            self.canvas.itemconfigure(self.canvas_img, image=self.photo)
        for _ in range(50):
            try:
                kind, payload = self.messages.get_nowait()
            except queue.Empty:
                break
            if kind == "log":
                self.log(*payload)
            elif kind == "status":
                self.status.configure(text=payload)
            elif kind == "result":
                name, ok, missing, present, summary = payload
                extra = []
                if missing:
                    extra.append(f"missing {missing}")
                if present:
                    extra.append(f"should not say {present}")
                self.log(f"{'PASS' if ok else 'FAIL'}  {name}  {'; '.join(extra)}", "PASS" if ok else "FAIL")
                for line in summary:
                    self.log(f"      {line}", "SYSTEM")
        self.root.after(30, self.poll)


def _sounddevice():
    try:
        import sounddevice as sd
        sd.query_devices()
        return sd
    except Exception:
        return None


def main(folder: Optional[str] = None) -> None:
    root = tk.Tk()
    app = App(root, Path(folder) if folder else APP_DIR)

    def on_close():
        app.close()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else None)
