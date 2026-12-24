"""Shared data types passed between pipeline stages."""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum
from typing import List, Optional, Tuple

# COCO class names used by YOLO models (index = class id).
COCO_NAMES = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
    "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
    "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
    "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
    "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
    "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup",
    "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
    "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
    "hair drier", "toothbrush",
]

TRAFFIC_LIGHT_ID = 9

# What the user hears for each class that matters while walking.
# Classes not listed here are ignored as obstacles (the depth/ultrasonic
# corridor checks still catch anything physically in the way).
SPOKEN_LABELS = {
    0: "person", 1: "bicycle", 2: "car", 3: "motorcycle", 5: "bus", 7: "truck",
    10: "fire hydrant", 11: "sign", 12: "parking meter", 13: "bench", 16: "dog",
    24: "bag", 25: "umbrella", 28: "suitcase", 36: "skateboard", 56: "chair",
    57: "sofa", 58: "plant", 60: "table",
}

# Classes that can move fast toward the user.
MOVING_CLASSES = {0, 1, 2, 3, 5, 7, 16, 36}


class Priority(IntEnum):
    URGENT = 0
    WARNING = 1
    SYSTEM = 2
    INFO = 3


@dataclass
class Pose:
    """Camera orientation. pitch > 0 = looking down; roll > 0 = right side down."""
    pitch_rad: float
    roll_rad: float
    from_imu: bool = False
    timestamp: float = 0.0


@dataclass
class Detection:
    box: Tuple[float, float, float, float]  # x1, y1, x2, y2 in pixels
    score: float
    class_id: int

    @property
    def label(self) -> str:
        if 0 <= self.class_id < len(COCO_NAMES):
            return COCO_NAMES[self.class_id]
        return f"class {self.class_id}"

    @property
    def width(self) -> float:
        return self.box[2] - self.box[0]

    @property
    def height(self) -> float:
        return self.box[3] - self.box[1]

    @property
    def center(self) -> Tuple[float, float]:
        return ((self.box[0] + self.box[2]) / 2.0, (self.box[1] + self.box[3]) / 2.0)


# Left/ahead/right border: this far to the side of the walking line (m).
SIDE_BORDER_M = 0.35


@dataclass
class Obstacle:
    source: str                 # "camera", "depth", "ultrasonic" or "radar"
    label: str                  # what the user hears, e.g. "person", "obstacle"
    forward_m: float            # distance along the walking direction
    lateral_m: float            # + = right of the user, - = left
    in_corridor: bool
    height_band: str = "body"   # "low", "body" or "head"
    closing_mps: float = 0.0    # + = getting closer
    ttc_s: float = float("inf")
    track_id: Optional[int] = None
    class_id: Optional[int] = None
    behind: bool = False
    # True when the distance is an upper bound (object cut off by the frame edge).
    distance_is_max: bool = False
    # True for an ultrasonic obstacle kept after it left the beam (not measured now).
    held: bool = False
    # False for a camera track whose closing speed is measured over too short
    # a time to be trusted for "stop" (alerts.camera_stop_min_history_s).
    closing_confirmed: bool = True
    # Gap between the walking line and the obstacle's nearest edge (m), or None
    # when unknown (an ultrasonic echo): unknown counts as in the path.
    clearance_m: Optional[float] = None

    @property
    def side(self) -> str:
        if self.behind:
            return "behind"
        if self.lateral_m < -SIDE_BORDER_M:
            return "left"
        if self.lateral_m > SIDE_BORDER_M:
            return "right"
        return "ahead"

    @property
    def key(self) -> str:
        if self.track_id is not None:
            return f"{self.source}:{self.track_id}"
        return f"{self.source}:{self.label}"


@dataclass
class ModuleEvent:
    """Something a specialist module wants the user to know."""
    key: str                    # e.g. "traffic_light", "steps", "zebra"
    fragments: List[str]        # spoken in order, e.g. ["traffic light", "appears red"]
    priority: Priority = Priority.INFO
    tone: Optional[str] = "info"


@dataclass
class SystemStatus:
    view_blocked: bool = False
    low_light: bool = False
    blurry: bool = False
    hot: bool = False
    undervoltage: bool = False
    low_memory: bool = False
    # 0 = fine, 1 = tight (< 2 x mem_warn_mb), 2 = low (< mem_warn_mb),
    # 3 = critical (< mem_warn_mb / 2). See Pipeline.save_memory().
    memory_level: int = 0
    slow: bool = False
    fps: float = 0.0
    temperature_c: Optional[float] = None
    mem_available_mb: Optional[float] = None
    battery_pct: Optional[float] = None
    pose_ok: bool = True
    camera_ok: bool = True
    events: List[ModuleEvent] = field(default_factory=list)

    @property
    def can_confirm_clear(self) -> bool:
        return (self.camera_ok and not self.view_blocked and not self.low_light
                and not self.blurry and not self.slow and self.pose_ok)


@dataclass
class Scene:
    timestamp: float
    obstacles: List[Obstacle]
    # Free sides for "space on left/right" ("left", "right").
    free_sides: List[str]
    # True when the sensors in use can vouch for an empty corridor.
    clear_confident: bool
    pose: Optional[Pose] = None


@dataclass
class Alert:
    priority: Priority
    key: str
    fragments: List[str]
    tone: Optional[str] = None
    pan: float = 0.0            # -1 = left ear, +1 = right ear
    interrupt: bool = False
    created: float = 0.0

    @property
    def text(self) -> str:
        """Readable form for logs and captions: "person ahead near, space on left"."""
        out = ""
        for f in (f.strip() for f in self.fragments):
            if not f:
                continue
            sep = ", " if out and f.startswith("space on") else " "
            out = out + sep + f if out else f
        return out
