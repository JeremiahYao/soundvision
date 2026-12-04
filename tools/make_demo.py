#!/usr/bin/env python3
"""Render a demo video of the simulator, with the alert audio.

    python tools/make_demo.py                       # all demo scenes -> soundvision_demo.mp4
    python tools/make_demo.py --scenes bicycle_fast glass_door --out short.mp4

Left: what the camera sees, with what SoundVision detected.
Right: a top-down map. Filled shapes are where things really are; rings are
where SoundVision measured them. Bottom: what the user hears.

The simulated hardware follows config.yaml and the parts' datasheets (see
SimSpecs in soundvision/sim.py). Best with ffmpeg installed (adds the sound
track); without it the sound is saved as a .wav next to the video.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from soundvision.audio.recording import OfflineAudio  # noqa: E402
from soundvision.config import load_config  # noqa: E402
from soundvision.geometry import CameraModel  # noqa: E402
from soundvision.sim import SimSpecs, scenarios  # noqa: E402
from soundvision.simsession import SimSession  # noqa: E402
from soundvision.viz import SR, TITLES, Frames, Renderer, card  # noqa: E402

DEMO_SCENES = ["approach_person", "bicycle_fast", "glass_door", "rear_approach",
               "traffic_light", "zebra", "steps", "blocked"]
SIM_OVERRIDES = {"detector": {"backend": "sim"}, "imu": {"enabled": False},
                 "buttons": {"enabled": False}, "system": {"log_alerts": False}}


def render_video(scene_names, out_path, cfg_factory, specs=None, intro=True, progress=None):
    """Render scenes to a video. cfg_factory() returns a fresh Config each time."""
    cfg = cfg_factory()
    camera = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    specs = specs or SimSpecs.from_config(cfg)
    fps = specs.process_fps
    out = Frames(Path(out_path), fps)
    audio = OfflineAudio(cfg.audio, SR)

    def hold(img, seconds):
        for _ in range(int(seconds * fps)):
            out.add(img, out.silent())

    if intro:
        hold(card(["SoundVision v1", "Simulator demo"],
                  ["Simulated with the real hardware specs:"] + specs.describe(cfg, camera)
                  + ["Raspberry Pi 5 + AI HAT+ pipeline, same code as on the device."]), 6.0)
    all_scenes = scenarios()
    for i, name in enumerate(scene_names):
        sc = all_scenes[name]
        title = TITLES.get(name, name)
        hold(card([title], [sc.description]), 2.5)
        renderer = Renderer(cfg, camera)
        audio.reset()
        last = {"img": card([title], [])}

        def on_frame(world, pipe, frame, res, aud, _title=title, _r=renderer):
            last["img"] = _r.compose(world, pipe, frame, res, aud, _title)
            out.add(last["img"], aud.render(world.t, fps))

        session = SimSession(sc, cfg_factory(), specs=specs, audio=audio)
        session.run(on_frame)
        session.close()
        audio.mixer.set_beep(None, 0.0)
        for _ in range(int(1.2 * fps)):
            out.add(last["img"], audio.render(None, fps))
        if progress:
            progress(i + 1, len(scene_names))
    if intro:
        hold(card(["Simulation, not real-world results"],
                  ["Geometry, timing and alert logic match the real hardware.",
                   "Detection accuracy on real streets needs real testing."],
                  accent=(100, 165, 255)), 4.0)
    return out.finish(), out.has_sound


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenes", nargs="*", default=DEMO_SCENES)
    ap.add_argument("--out", default="soundvision_demo.mp4")
    ap.add_argument("--config", default="config.yaml")
    args = ap.parse_args()
    path = args.config if Path(args.config).exists() else None
    out, sound = render_video(args.scenes, args.out, lambda: load_config(path, SIM_OVERRIDES))
    print(f"saved {out}" + ("" if sound else " (no ffmpeg: sound saved as .wav beside it)"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
