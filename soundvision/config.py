"""All settings for SoundVision v1.

Every value has a working default. To change one, put it in config.yaml
(same section and field names) instead of editing this file, e.g.

    mount:
      camera_height_m: 1.25
    alerts:
      distance_style: metres

Load order: defaults below -> config.yaml -> command-line flags.
"""
from __future__ import annotations

import dataclasses
import logging
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

log = logging.getLogger(__name__)


@dataclass
class CameraConfig:
    # "picamera" (ribbon-cable camera on the Pi), "opencv:0" (USB webcam / laptop),
    # a video file path, or "sim" (synthetic frames from the simulator).
    source: str = "picamera"
    # Size of the picture the pipeline works on, after it is turned upright.
    # Camera Module 3 Wide: read at 640 x 360 (16:9, the whole sensor) and
    # mounted on its side in the casing, so the picture is 360 wide x 640 tall.
    width: int = 360
    height: int = 640
    fps: int = 30
    # Diagonal field of view of a plain (pinhole) lens that matches the
    # Camera Module 3 Wide's 102 x 67 deg view. Its "120 deg" spec includes the
    # stretched corners; tools/calibrate_camera.py measures the real lens.
    diag_fov_deg: float = 107.0
    # The camera board sits on its side (portrait), so the view is tall: it sees
    # the ground near your feet and head-height obstacles at the same time.
    # Frames are turned upright in software: 90 = clockwise, 270 = anticlockwise,
    # 0 = landscape. If the picture is upside down (tools/check_hardware.py
    # camera saves one), swap 90 and 270.
    rotate_deg: int = 90
    # Fixed focus, in dioptres (1 / distance in metres). 1.0 = focused at 1 m,
    # which keeps everything from about 0.4 m to far away sharp on the wide lens
    # and stops autofocus hunting while you walk. -1 = autofocus. Ignored by
    # cameras without a focus motor.
    focus_dioptres: float = 1.0
    # Optional file written by tools/calibrate_camera.py (overrides diag_fov_deg).
    calibration_file: str = "calibration/camera.yaml"
    # Short exposure reduces motion blur while walking (darker in low light).
    short_exposure: bool = True
    hflip: bool = False
    vflip: bool = False


@dataclass
class MountConfig:
    # Height of the camera lens above the ground while the user stands upright.
    camera_height_m: float = 1.30
    # Used for the head-height part of the walking corridor.
    user_height_m: float = 1.70
    # Camera tilt below horizontal, used when the IMU is off or not working.
    # The casing is designed for 16 deg: with the camera on its side, 15-17 deg
    # works for every body height tested (tools/sweep_mount.py camera).
    nominal_pitch_deg: float = 16.0
    # Camera pitch/roll minus IMU pitch/roll. Set with tools/check_hardware.py imu.
    imu_pitch_offset_deg: float = 0.0
    imu_roll_offset_deg: float = 0.0
    # Outside these limits for monitors.adjust_hold_s (3 s) the device says
    # "adjust device". The casing holds the camera at 15-17 deg; 10-22 deg leaves
    # room for chest bounce and leaning while walking but catches a harness
    # that has slipped far enough to shorten or lengthen the distances.
    pitch_min_deg: float = 10.0
    pitch_max_deg: float = 22.0
    roll_max_deg: float = 25.0


@dataclass
class DetectorConfig:
    # "hailo" (AI HAT+), "ultralytics" (laptop CPU/GPU), "sim" (simulator), "none".
    backend: str = "hailo"
    # Detection HEF with on-chip NMS, e.g. yolov8n.hef or yolov11n.hef from the
    # Hailo Model Zoo (hailo8l versions). See README "Models".
    hef_path: str = "/usr/share/hailo-models/yolov8s_h8l.hef"
    ultralytics_model: str = "yolo11n.pt"
    score_threshold: float = 0.35
    # Run the detector on every Nth frame only (1 = every frame).
    every_n_frames: int = 1


@dataclass
class DepthConfig:
    # "geometry": distance from where objects touch the ground (fast, no extra model).
    # "hailo": depth model on the AI HAT+, scaled to metres from the ground plane.
    mode: str = "geometry"
    hef_path: str = "models/scdepthv3.hef"
    # How to turn the model output into relative depth: "scdepthv3", "raw" or "inverse".
    postprocess: str = "scdepthv3"
    every_n_frames: int = 2
    # Ground-plane fit must explain at least this much of the variation (R^2).
    min_fit_r2: float = 0.6
    # Sample grid for the walking-corridor check (columns x rows).
    grid_cols: int = 48
    grid_rows: int = 36
    # A corridor obstacle needs at least this many grid points.
    min_points: int = 6


@dataclass
class CorridorConfig:
    # Half the width of the walking corridor (shoulders plus margin). Anything
    # in it is warned about.
    half_width_m: float = 0.45
    # "Stop" only for something that would hit the body: its nearest edge less
    # than this from the walking line (half the shoulder width, about 0.23 m,
    # plus 5 cm). A post or door frame further out gets a warning, not "stop".
    # An ultrasonic echo whose direction is unknown counts as straight ahead.
    stop_half_width_m: float = 0.28
    # Ignore anything lower than this: the cane covers the ground.
    min_height_m: float = 0.25
    # Corridor extends this far above the user's head.
    head_margin_m: float = 0.15
    max_range_m: float = 5.0
    # Width of the left/right side zones used for "space on left/right".
    side_width_m: float = 1.2


@dataclass
class UltrasonicConfig:
    enabled: bool = True
    port: str = "/dev/ttyAMA0"
    baudrate: int = 9600
    min_m: float = 0.25
    max_m: float = 4.5
    # Mount angle relative to the camera, degrees down (- = up). The casing aims
    # the beam 5 deg above the camera, i.e. 11 deg below horizontal when the camera
    # is at 16 deg (tools/sweep_mount.py ultrasonic). Aimed higher, it reaches
    # further but reports door frames and walkway roofs as obstacles (scenarios
    # doorway and covered_walkway). 0 = same direction as the camera.
    mount_pitch_deg: float = -5.0
    # How far the sensor sits below the camera lens when worn: the casing holds
    # its centre about 72 mm below the lens (casing/build_casing.py, lens_xz()
    # and us_point()). Used to work out where the beam meets the ground.
    below_camera_m: float = 0.07
    # Half the beam width (A02YYUW datasheet: 60 deg sensing angle); used to
    # ignore echoes from the ground.
    half_beam_deg: float = 30.0
    # Readings this close to the expected ground echo are ignored.
    ground_echo_margin_m: float = 0.25
    # Readings older than this are treated as missing (sensor not working).
    stale_s: float = 0.5
    # No new reading for this long means no echo came back: something that
    # was closing in has left the beam, so the hold starts (some sensors send
    # nothing instead of the ground echo). About 3 missed readings.
    lost_after_s: float = 0.3
    # A new echo this much further away than the tracked one should be by now
    # (at its closing speed) means the nearer thing has left the beam while
    # something further on (a lamp post beside a sign) still echoes. Readings
    # vary by about +-3 cm (accuracy and chest bob).
    exit_jump_m: float = 0.10
    # Something closing in that drops out of the beam (the top edge of the beam
    # passes under a forehead-height awning at about 1 m) is kept this long,
    # moved closer at the speed it was closing, so it still gets "stop".
    # Only when it was closing at between hold_min_mps and hold_max_mps.
    hold_s: float = 1.5
    hold_min_mps: float = 0.3
    hold_max_mps: float = 2.5
    # The held obstacle moves closer at the walking speed worked out from the
    # readings (perception._echo_speed), but never slower than this: with only
    # a few readings the speed is unknown, and a held obstacle that moves too
    # slowly gets its "stop" too late.
    hold_min_walk_mps: float = 0.8
    # When the echo is lost, check the camera picture for a post standing
    # beside the path where one would leave the side of the beam, and drop the
    # hold if there is one and no awning edge (soundvision/exitcheck.py).
    exit_check: bool = True


@dataclass
class RadarConfig:
    # The design document lists the rear radar for v2; it is on by default
    # because the part is in the v1 build. Set to false to switch it off.
    enabled: bool = True
    port: str = "/dev/ttyAMA2"
    baudrate: int = 256000
    max_range_m: float = 6.0
    # Height of the radar pod on the upper back, and its tilt: degrees below
    # horizontal (+ = aimed down, - = aimed up), with the user standing upright.
    # The LD2450 sees +-35 deg up and down; keep the user's swinging arms below that.
    # Used by the simulator (tools/sweep_mount.py radar): pod just below the base
    # of the neck, aimed 5 deg up.
    mount_height_m: float = 1.40
    mount_pitch_deg: float = -5.0
    # Warn when something behind closes at least this fast...
    min_closing_mps: float = 1.2
    # ...and would reach the user within this many seconds.
    alert_ttc_s: float = 3.0
    stale_s: float = 0.5
    # A target counts only once it has been followed over at least this many
    # reports (about 10 a second) and its distance changes smoothly (straight-
    # line fit within max_jitter_m). Very brief or jumpy targets are rain,
    # leaves, or the wearer's own arm. A longer wait would cost warning time:
    # a bicycle at 5 m/s gets about 1 s of warning as it is.
    min_track_points: int = 3
    max_jitter_m: float = 0.25


@dataclass
class ImuConfig:
    enabled: bool = True
    i2c_bus: int = 1
    address: int = 0x68
    rate_hz: float = 100.0
    # Which sensor axis points forward, right and down on the device, e.g. "x,-y,-z".
    # Check with: python tools/check_hardware.py imu
    axes: str = "x,y,z"
    # Complementary filter weight on the gyro (0..1).
    gyro_weight: float = 0.98


@dataclass
class ButtonConfig:
    enabled: bool = True
    # BCM GPIO numbers. Wire each button between the pin and GND.
    ahead_pin: int = 17
    mode_pin: int = 27
    hold_s: float = 1.0
    shutdown_hold_s: float = 3.0
    allow_shutdown: bool = True


@dataclass
class AudioConfig:
    # "sounddevice" plays through the USB sound card; "print" only prints text.
    backend: str = "sounddevice"
    # Part of the output device name, e.g. "USB". Empty = system default.
    device: str = "USB"
    sample_rate: int = 48000
    volume: float = 0.8
    # Piper voice (.onnx with its .onnx.json next to it). See README "Voice".
    voice_path: str = "voices/en_US-amy-medium.onnx"
    # Fall back to espeak-ng when Piper is not installed.
    espeak_fallback: bool = True
    cache_dir: str = "cache/speech"
    # Gap between joined phrase fragments, in seconds.
    fragment_gap_s: float = 0.06
    # Free the voice's memory once it has been unused this long (0 = never).
    # Saved phrases, including "stop", keep playing; a new phrase reloads it.
    unload_voice_idle_s: float = 60.0


@dataclass
class AlertConfig:
    # Urgent ("stop") when time to collision is below this...
    urgent_ttc_s: float = 1.5
    # ...and the object is closing faster than walking pace, or is this close.
    urgent_moving_mps: float = 1.8
    urgent_distance_m: float = 0.8
    # For something the camera tracks in the path (a person, a bicycle) closing
    # faster than this, the "this close" distance grows smoothly from
    # urgent_distance_m to closing x urgent_ttc_s at urgent_moving_mps, so a
    # person walking toward the user doesn't wait until 0.8 m (alerts.py,
    # urgent_distance).
    urgent_blend_from_mps: float = 1.0
    # A camera track's closing speed may say "stop" (for something beyond
    # urgent_distance_m) only once it is measured over at least this long, or
    # when the box has been growing steadily since the track began (closing
    # in within 2 x urgent_ttc_s). A few frames of a far object's distance
    # jump by +-0.5 m and can look like 5 m/s (perception.py,
    # camera_obstacles). 0 turns this off.
    camera_stop_min_history_s: float = 0.5
    # Warning beeps for corridor obstacles closer than this.
    warn_distance_m: float = 3.0
    quiet_warn_distance_m: float = 1.5
    # Beep interval at the closest and furthest warning distance.
    beep_fast_s: float = 0.15
    beep_slow_s: float = 0.9
    # Repeat the warning phrase for the same obstacle after this long. Sooner
    # only when it comes into a closer distance band: not because its side word
    # changed, and not for a re-detected object with the same words.
    warn_repeat_s: float = 6.0
    # The side word (left / ahead / right) of a tracked object changes only once
    # it is this far past the border, so it doesn't flip on the border.
    side_hysteresis_m: float = 0.10
    urgent_cooldown_s: float = 2.5
    # "stop" again for the same object within urgent_repeat_s only once it is
    # urgent_closer_m closer than at its last "stop". A new object, or one that
    # came closer, gets "stop" at once as before.
    urgent_repeat_s: float = 6.0
    urgent_closer_m: float = 0.15
    info_cooldown_s: float = 20.0
    system_cooldown_s: float = 45.0
    # "Path clear" only after the corridor has been clear this long.
    clear_hold_s: float = 3.0
    clear_range_m: float = 4.0
    # "bands" = very close / near / ahead; "metres" = about N metres.
    distance_style: str = "bands"
    near_m: float = 2.0
    very_close_m: float = 1.0


@dataclass
class ModuleConfig:
    traffic_light: bool = True
    zebra: bool = True
    steps: bool = True
    # Frames that must agree before a traffic light colour is spoken.
    light_window: int = 7
    light_agree: int = 5
    # Run zebra/steps checks every Nth frame.
    ground_check_every: int = 3
    # Second look for far-away traffic lights: every Nth frame, run the
    # detector again on the middle half of the frame above the horizon,
    # enlarged 2x. A pedestrian signal across a 15-20 m road is only about
    # 5 x 9 pixels in the 360 x 640 picture, too small for YOLO to find. Costs
    # one extra detector run every Nth frame. Off until tested on the Pi.
    light_zoom: bool = False
    light_zoom_every: int = 3


@dataclass
class MonitorConfig:
    dark_level: float = 12.0
    low_light_level: float = 40.0
    blur_threshold: float = 12.0
    blocked_hold_s: float = 2.0
    temp_warn_c: float = 80.0
    min_fps: float = 6.0
    slow_hold_s: float = 3.0
    # Battery estimate (the power bank cannot report its charge to the Pi).
    battery_wh: float = 72.0
    battery_usable_fraction: float = 0.8
    average_power_w: float = 8.0
    battery_warn_pct: List[int] = field(default_factory=lambda: [30, 15, 5])
    # The Pi 5 has 1 GB of RAM. When free memory runs short, extras are dropped
    # in steps so obstacle warnings keep going (Pipeline.save_memory):
    #   below 2 x mem_warn_mb: traffic light zoom off, voice unloaded for good
    #   below mem_warn_mb: say "memory low, obstacle warnings only"; traffic
    #     lights, steps, zebra crossings and the depth model stop
    #   below mem_warn_mb / 2: only the essential phrases stay in memory
    # Dropped features stay off until SoundVision restarts.
    mem_warn_mb: float = 60.0
    adjust_hold_s: float = 3.0


@dataclass
class SystemConfig:
    log_dir: str = "logs"
    # Write every spoken alert to a text log (no images are ever stored).
    log_alerts: bool = True
    # Tell systemd we are alive (only when run as a service with WatchdogSec).
    systemd_watchdog: bool = True
    show_hud: bool = False


@dataclass
class RecordConfig:
    """`python -m soundvision --record` (off unless asked for): a small video
    and the sensor readings of a walk, to replay on a laptop with --replay.
    Recordings show people in public: delete them once checked."""
    dir: str = "recordings"
    fps: float = 5.0              # video frames a second (the pipeline still runs at full speed)
    scale: float = 0.5            # video size: 0.5 x 360 x 640 = 180 x 320
    # Recording stops (and says "recording stopped") when one recording reaches
    # max_mb, or when the SD card has less than min_free_disk_mb left.
    max_mb: float = 300.0         # about 1.5 hours at the defaults
    min_free_disk_mb: float = 1000.0


@dataclass
class Config:
    camera: CameraConfig = field(default_factory=CameraConfig)
    mount: MountConfig = field(default_factory=MountConfig)
    detector: DetectorConfig = field(default_factory=DetectorConfig)
    depth: DepthConfig = field(default_factory=DepthConfig)
    corridor: CorridorConfig = field(default_factory=CorridorConfig)
    ultrasonic: UltrasonicConfig = field(default_factory=UltrasonicConfig)
    radar: RadarConfig = field(default_factory=RadarConfig)
    imu: ImuConfig = field(default_factory=ImuConfig)
    buttons: ButtonConfig = field(default_factory=ButtonConfig)
    audio: AudioConfig = field(default_factory=AudioConfig)
    alerts: AlertConfig = field(default_factory=AlertConfig)
    modules: ModuleConfig = field(default_factory=ModuleConfig)
    monitors: MonitorConfig = field(default_factory=MonitorConfig)
    system: SystemConfig = field(default_factory=SystemConfig)
    record: RecordConfig = field(default_factory=RecordConfig)

    def to_dict(self) -> Dict[str, Any]:
        return dataclasses.asdict(self)


def _apply(obj: Any, values: Dict[str, Any], path: str = "") -> None:
    for key, value in values.items():
        name = f"{path}{key}"
        if not hasattr(obj, key):
            log.warning("config: unknown setting %s (ignored)", name)
            continue
        current = getattr(obj, key)
        if dataclasses.is_dataclass(current) and isinstance(value, dict):
            _apply(current, value, name + ".")
            continue
        if isinstance(current, bool):
            value = bool(value)
        elif isinstance(current, int) and not isinstance(value, bool):
            value = int(value)
        elif isinstance(current, float):
            value = float(value)
        setattr(obj, key, value)


def load_config(path: Optional[str] = "config.yaml",
                overrides: Optional[Dict[str, Any]] = None) -> Config:
    cfg = Config()
    if path and Path(path).exists():
        try:
            import yaml  # type: ignore
        except ImportError:
            log.warning("PyYAML not installed; ignoring %s", path)
        else:
            with open(path, "r", encoding="utf-8") as fh:
                data = yaml.safe_load(fh) or {}
            if not isinstance(data, dict):
                raise ValueError(f"{path} must contain sections like 'mount:'")
            _apply(cfg, data)
    if overrides:
        _apply(cfg, overrides)
    return cfg


def video_size(path: str):
    """(width, height) of a video file's frames, or None."""
    try:
        import cv2
        cap = cv2.VideoCapture(path)
        ok, frame = cap.read()
        cap.release()
        return (frame.shape[1], frame.shape[0]) if ok else None
    except Exception:
        return None


def laptop_overrides(video: Optional[str] = None) -> Dict[str, Any]:
    """Laptop settings; with `video`, read that file (upright, at its own size)
    instead of the webcam."""
    out = _laptop_overrides()
    if video:
        out["camera"] = dict(out["camera"], source=video)
        size = video_size(video)
        if size is not None:
            out["camera"]["width"], out["camera"]["height"] = size
    return out


def _laptop_overrides() -> Dict[str, Any]:
    """Settings for running on a laptop with a webcam and no Pi hardware."""
    return {
        # A laptop webcam is upright, 4:3 and about 78 deg diagonal
        # (tools/calibrate_camera.py measures yours).
        "camera": {"source": "opencv:0", "width": 640, "height": 480, "diag_fov_deg": 78.0,
                   "rotate_deg": 0, "focus_dioptres": -1.0},
        "detector": {"backend": "ultralytics"},
        "depth": {"mode": "geometry"},
        "ultrasonic": {"enabled": False},
        "radar": {"enabled": False},
        "imu": {"enabled": False},
        "buttons": {"enabled": False},
        "audio": {"device": ""},
        "system": {"systemd_watchdog": False, "show_hud": True},
    }
