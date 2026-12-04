#!/usr/bin/env python3
"""Render a demo video of the simulator, with the alert audio.

    python tools/make_demo.py                       # all demo scenes -> soundvision_demo.mp4
    python tools/make_demo.py --scenes bicycle_fast glass_door --out short.mp4

Left: what the camera sees, with what SoundVision detected.
Right: a top-down map. Filled shapes are where things really are; rings are
where SoundVision measured them. Bottom: what the user hears.

The simulated hardware follows config.yaml and the parts' datasheets (see
SimSpecs in soundvision/sim.py). Needs ffmpeg. Speech uses the Piper voice if
installed, otherwise espeak-ng.
"""
from __future__ import annotations

import argparse
import math
import shutil
import subprocess
import sys
import tempfile
import wave
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from soundvision.app import run_scenario  # noqa: E402
from soundvision.audio.recording import OfflineAudio  # noqa: E402
from soundvision.config import load_config  # noqa: E402
from soundvision.geometry import CameraModel  # noqa: E402
from soundvision.sim import SimSpecs, scenarios  # noqa: E402

W, H = 1280, 720
CAM_W, CAM_H = 853, 640
MAP_X, MAP_W, MAP_H = 853, 427, 480
PX_PER_M = 40.0
MAP_FWD, MAP_BACK = 9.0, 3.0
SR = 48000

DEMO_SCENES = ["approach_person", "bicycle_fast", "glass_door", "rear_approach",
               "traffic_light", "zebra", "steps", "blocked"]

TITLES = {
    "approach_person": "Walking toward a person",
    "bicycle_fast": "A bicycle riding straight at you",
    "glass_door": "A glass door the camera can't see",
    "rear_approach": "Something fast from behind",
    "traffic_light": "Waiting at a traffic light",
    "zebra": "Walking up to a zebra crossing",
    "steps": "Steps ahead",
    "blocked": "Something covers the lens",
    "person_passing": "Someone crossing in front",
    "clear_after_person": "Path clears",
}

PRIORITY_RGB = {"URGENT": (235, 70, 60), "WARNING": (245, 165, 40),
                "SYSTEM": (100, 165, 255), "INFO": (110, 205, 130)}
CLASS_RGB = {0: (240, 150, 60), 1: (90, 200, 90), 9: (60, 60, 60), None: (120, 210, 230)}


def font(size: int, bold: bool = False):
    from PIL import ImageFont
    names = (["DejaVuSans-Bold.ttf", "arialbd.ttf", "Arial Bold.ttf"] if bold
             else ["DejaVuSans.ttf", "arial.ttf", "Arial.ttf"])
    for base in ["/usr/share/fonts/truetype/dejavu/", "C:/Windows/Fonts/", "/Library/Fonts/", ""]:
        for n in names:
            try:
                return ImageFont.truetype(base + n, size)
            except OSError:
                continue
    return ImageFont.load_default()


F_TITLE, F_SUB, F_TEXT, F_SMALL, F_CAP = font(44, True), font(24), font(18), font(14), font(26, True)


class Frames:
    """Pipes frames to ffmpeg and collects the audio."""

    def __init__(self, path: Path, fps: float):
        self.fps = fps
        self.tmp = Path(tempfile.mkdtemp())
        self.video_tmp = self.tmp / "video.mp4"
        self.out = path
        self.audio: list = []
        self.proc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{W}x{H}", "-r", str(fps), "-i", "-", "-c:v", "libx264",
             "-preset", "veryfast", "-crf", "22", "-pix_fmt", "yuv420p", str(self.video_tmp)],
            stdin=subprocess.PIPE)

    def add(self, rgb: np.ndarray, sound: np.ndarray) -> None:
        self.proc.stdin.write(np.ascontiguousarray(rgb, dtype=np.uint8).tobytes())
        self.audio.append(sound)

    def silent(self) -> np.ndarray:
        return np.zeros((int(round(SR / self.fps)), 2), np.float32)

    def finish(self) -> None:
        self.proc.stdin.close()
        self.proc.wait()
        wav = self.tmp / "audio.wav"
        pcm = (np.clip(np.concatenate(self.audio), -1, 1) * 32767).astype("<i2")
        with wave.open(str(wav), "wb") as wf:
            wf.setnchannels(2)
            wf.setsampwidth(2)
            wf.setframerate(SR)
            wf.writeframes(pcm.tobytes())
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(self.video_tmp), "-i", str(wav),
                        "-c:v", "copy", "-c:a", "aac", "-b:a", "128k", "-shortest", str(self.out)],
                       check=True)
        shutil.rmtree(self.tmp, ignore_errors=True)


def card(lines_big, lines_small, accent=(110, 205, 130)) -> np.ndarray:
    from PIL import Image, ImageDraw
    img = Image.new("RGB", (W, H), (18, 22, 28))
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, 12, H], fill=accent)
    y = 220 if len(lines_small) < 4 else 140
    for t in lines_big:
        d.text((90, y), t, font=F_TITLE, fill=(240, 240, 240))
        y += 62
    y += 18
    for t in lines_small:
        d.text((92, y), t, font=F_SUB if len(lines_small) < 4 else F_TEXT, fill=(185, 195, 205))
        y += 38 if len(lines_small) < 4 else 32
    return np.asarray(img)


class Renderer:
    def __init__(self, cfg, camera: CameraModel):
        self.cfg = cfg
        self.cam = camera
        self.caption = None      # (text, priority, until)
        self.beep_flash = 0

    # ---------------------------------------------------------------- camera view
    def camera_view(self, frame, world, pipe, res):
        import cv2
        # draw on a copy of the scene without objects, so the overlays sit on the
        # ground and the figures drawn next cover them naturally
        img = world.render(world.pose(), draw_objects=False) if not world.sc.dark else frame.copy()
        g = world.ground
        fwd = np.linspace(0.6, 6.0, 30)
        for side in (-self.cfg.corridor.half_width_m, self.cfg.corridor.half_width_m):
            u, v, ok = g.project(fwd, np.full_like(fwd, side))
            pts = np.array([(a, b) for a, b, o in zip(u, v, ok)
                            if o and np.isfinite(a) and np.isfinite(b)], np.int32)
            if len(pts) > 1:
                cv2.polylines(img, [pts], False, (90, 220, 90), 1, cv2.LINE_AA)
        if not world.sc.dark:
            for o in sorted(world.sc.objects, key=lambda o: -o.forward):
                if world._active(o):
                    self.figure(img, world, o)
        known = {o.track_id: o for o in res.scene.obstacles if o.source == "camera"}
        labels = []
        for tr in res.tracks:
            x1, y1, x2, y2 = (int(v) for v in tr.det.box)
            o = known.get(tr.id)
            colour = (60, 60, 235) if (o and o.in_corridor) else (40, 200, 250)
            cv2.rectangle(img, (x1, y1), (x2, y2), colour, 2, cv2.LINE_AA)
            text = tr.det.label
            if o is not None:
                text += f"  {o.forward_m:.1f} m"
                if o.ttc_s < 9:
                    text += f"  TTC {o.ttc_s:.1f} s"
            labels.append((x1, y1, text, colour))
        img = cv2.resize(img, (CAM_W, CAM_H), interpolation=cv2.INTER_LINEAR)
        s = CAM_W / frame.shape[1]
        return img, [(int(x * s), int(y * s), t, c) for x, y, t, c in labels]

    def figure(self, img, world, o):
        """A recognisable drawing of a simulated object inside its box."""
        import cv2
        box = world._box(o)
        if box is None:
            return
        x1, y1, x2, y2 = box
        w, h = x2 - x1, y2 - y1
        cx = (x1 + x2) / 2
        P = lambda x, y: (int(round(x)), int(round(y)))  # noqa: E731
        if not o.visible:   # glass: faint, the camera does not "see" it
            overlay = img.copy()
            cv2.rectangle(overlay, P(x1, y1), P(x2, y2), (235, 220, 170), -1)
            cv2.addWeighted(overlay, 0.18, img, 0.82, 0, img)
            cv2.rectangle(img, P(x1, y1), P(x2, y2), (235, 220, 170), 1, cv2.LINE_AA)
            cv2.putText(img, "glass door", P(x1 + 6, y1 + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (235, 220, 170), 1, cv2.LINE_AA)
            return
        if o.class_id == 9:  # traffic light on a pole
            ug, vg, ok = world.ground.project(o.forward, o.lateral)
            if ok:
                cv2.line(img, P(cx, y2), P(ug, vg), (70, 70, 70), max(2, int(w * 0.15)))
            cv2.rectangle(img, P(x1, y1), P(x2, y2), (25, 25, 25), -1)
            for k, (col, on) in enumerate([((40, 40, 255), o.light == "red"),
                                           ((170, 255, 60), o.light == "green")]):
                cy = y1 + h * (0.27 if k == 0 else 0.73)
                cv2.circle(img, P(cx, cy), max(2, int(w * 0.33)), col if on else (60, 60, 60), -1,
                           cv2.LINE_AA)
            return
        if o.class_id in (0, 1):
            rider = o.class_id == 1
            shirt = (70, 170, 60) if rider else (40, 140, 240)
            body_bottom = y1 + h * (0.62 if rider else 0.55)
            r = h * 0.085
            cv2.circle(img, P(cx, y1 + r * 1.1), int(r), (140, 175, 215), -1, cv2.LINE_AA)
            cv2.rectangle(img, P(cx - w * 0.28, y1 + h * 0.19), P(cx + w * 0.28, body_bottom), shirt, -1)
            if rider:   # seen head-on: wheels are thin upright ellipses, handlebar across
                cv2.ellipse(img, P(cx, y2 - h * 0.17), (max(2, int(w * 0.07)), int(h * 0.17)), 0, 0, 360,
                            (25, 25, 25), -1, cv2.LINE_AA)
                cv2.line(img, P(cx - w * 0.42, y1 + h * 0.42), P(cx + w * 0.42, y1 + h * 0.42),
                         (50, 50, 50), max(2, int(h * 0.02)), cv2.LINE_AA)
                for sx in (-1, 1):
                    cv2.line(img, P(cx + sx * w * 0.25, y1 + h * 0.25), P(cx + sx * w * 0.42, y1 + h * 0.42),
                             (140, 175, 215), max(2, int(h * 0.025)), cv2.LINE_AA)
            else:
                for sx in (-1, 1):
                    cv2.rectangle(img, P(cx + sx * w * 0.04, body_bottom), P(cx + sx * w * 0.22, y2),
                                  (90, 55, 40), -1)
            return
        cv2.rectangle(img, P(x1, y1), P(x2, y2), (150, 150, 150), -1)

    # ---------------------------------------------------------------- map
    def m2p(self, forward, lateral):
        return (MAP_W / 2 + lateral * PX_PER_M, MAP_FWD * PX_PER_M - forward * PX_PER_M)

    def map_view(self, world, res):
        from PIL import Image, ImageDraw
        img = Image.new("RGB", (MAP_W, MAP_H), (30, 34, 40))
        d = ImageDraw.Draw(img, "RGBA")
        for m in range(-int(MAP_BACK), int(MAP_FWD) + 1):
            _, y = self.m2p(m, 0)
            d.line([(0, y), (MAP_W, y)], fill=(255, 255, 255, 18))
            if m > 0 and m % 2 == 0:
                d.text((4, y - 16), f"{m} m", font=F_SMALL, fill=(150, 155, 160))
        hw = self.cfg.corridor.half_width_m
        x0, y0 = self.m2p(5.0, -hw)
        x1, y1 = self.m2p(0.0, hw)
        d.rectangle([x0, y0, x1, y1], fill=(90, 220, 90, 28), outline=(90, 220, 90, 90))
        _, yw = self.m2p(self.cfg.alerts.warn_distance_m, 0)
        d.line([(x0, yw), (x1, yw)], fill=(245, 165, 40, 140), width=1)
        sc = world.sc
        # ground markings
        if sc.zebra_at is not None:
            for k in range(8):
                f0 = sc.zebra_at - world.travelled + k
                if -1 < f0 < MAP_FWD:
                    a = self.m2p(f0 + 0.5, -2.5)
                    b = self.m2p(f0, 2.5)
                    d.rectangle([a, b], fill=(235, 235, 235, 170))
        if sc.steps_at is not None:
            for k in range(6):
                f0 = sc.steps_at - world.travelled + 0.3 * k
                if 0 < f0 < MAP_FWD:
                    a, b = self.m2p(f0, -1.0), self.m2p(f0, 1.0)
                    d.line([a, b], fill=(200, 200, 200), width=3)
        # rear radar coverage and ultrasonic beam
        ux, uy = self.m2p(0, 0)
        r = world.specs.radar_range_m * PX_PER_M
        if self.cfg.radar.enabled:
            d.pieslice([ux - r, uy - r, ux + r, uy + r], 90 - 60, 90 + 60, fill=(190, 90, 220, 22))
        us = world._us_value
        if us is not None and self.cfg.ultrasonic.enabled:
            beam = math.radians(self.cfg.ultrasonic.half_beam_deg)
            reach = min(us, 4.5) * PX_PER_M
            d.polygon([(ux, uy), (ux - math.tan(beam) * reach, uy - reach),
                       (ux + math.tan(beam) * reach, uy - reach)], fill=(255, 235, 90, 26))
        # truth: filled shapes
        for o in sc.objects:
            if not world._active(o):
                continue
            a = self.m2p(o.forward + 0.15, o.lateral - o.width / 2)
            b = self.m2p(o.forward - 0.15, o.lateral + o.width / 2)
            col = CLASS_RGB.get(o.class_id, (200, 200, 200))
            if not o.visible:
                d.rectangle([a, b], outline=(120, 210, 230), width=2)
                d.text((b[0] + 4, a[1] - 2), "glass", font=F_SMALL, fill=(120, 210, 230))
            else:
                d.rectangle([a, b], fill=col + (230,))
        for rr in sc.rear:
            if world.t >= rr.appear_at and rr.distance < MAP_BACK + 3:
                x, y = self.m2p(-rr.distance, rr.lateral)
                d.ellipse([x - 7, y - 7, x + 7, y + 7], fill=(190, 90, 220))
        # what SoundVision measured: rings
        ring = {"camera": (255, 90, 90), "ultrasonic": (255, 235, 90), "depth": (255, 140, 0),
                "radar": (225, 140, 255)}
        for o in res.scene.obstacles:
            if o.forward_m < -MAP_BACK or o.forward_m > MAP_FWD:
                continue
            x, y = self.m2p(o.forward_m, o.lateral_m)
            c = ring.get(o.source, (255, 255, 255))
            d.ellipse([x - 9, y - 9, x + 9, y + 9], outline=c, width=2)
        # the user
        d.polygon([(ux, uy - 11), (ux - 8, uy + 7), (ux + 8, uy + 7)], fill=(255, 255, 255))
        d.text((8, 6), "Top view: filled = real, rings = measured", font=F_SMALL, fill=(170, 175, 180))
        lx, ly = 8, MAP_H - 22
        for name, c in (("camera", ring["camera"]), ("ultrasonic", ring["ultrasonic"]),
                        ("radar", ring["radar"])):
            d.ellipse([lx, ly + 3, lx + 12, ly + 15], outline=c, width=2)
            d.text((lx + 16, ly), name, font=F_SMALL, fill=(170, 175, 180))
            lx += 26 + d.textlength(name, font=F_SMALL)
        return np.asarray(img)

    # ---------------------------------------------------------------- whole frame
    def compose(self, world, pipe, frame, res, audio, scene_title):
        from PIL import Image, ImageDraw
        cam_img, labels = self.camera_view(frame, world, pipe, res)
        canvas = np.zeros((H, W, 3), np.uint8)
        canvas[:CAM_H, :CAM_W] = cam_img[:, :, ::-1]          # BGR -> RGB
        canvas[:MAP_H, MAP_X:MAP_X + MAP_W] = self.map_view(world, res)
        img = Image.fromarray(canvas)
        d = ImageDraw.Draw(img, "RGBA")
        for x, y, t, c in labels:
            tw = d.textlength(t, font=F_TEXT)
            ty = y - 24 if y - 24 >= 38 else y + 4
            d.rectangle([x, ty, x + tw + 8, ty + 22], fill=(0, 0, 0, 160))
            d.text((x + 4, ty), t, font=F_TEXT, fill=(c[2], c[1], c[0]))
        d.rectangle([0, 0, CAM_W, 34], fill=(0, 0, 0, 140))
        d.text((10, 6), f"{scene_title}   t = {world.t:4.1f} s", font=F_TEXT, fill=(235, 235, 235))
        # status panel
        sx, sy = MAP_X + 14, MAP_H + 10
        us = pipe.ultrasonic.latest(world.t) if pipe.ultrasonic else None
        us_real = (pipe.ultrasonic.obstacle_distance(world.t, res.scene.pose.pitch_rad,
                                                     self.cfg.mount.camera_height_m)
                   if pipe.ultrasonic and res.scene.pose else None)
        radar = [o for o in res.scene.obstacles if o.behind]
        pose = res.scene.pose
        lines = [
            (f"Ultrasonic: {us:.2f} m" + ("" if us_real is not None else " (ground echo, ignored)"))
            if us is not None else "Ultrasonic: nothing in range",
            ("Radar: " + ", ".join(f"{-o.forward_m:.1f} m behind, closing {o.closing_mps:.1f} m/s"
                                   for o in radar[:1])) if radar else "Radar: nothing behind",
            f"Camera tilt (IMU): {math.degrees(pose.pitch_rad):.1f} deg" if pose else "",
            f"Walking speed: {world.sc.user_speed:.1f} m/s",
            f"Distance mode: {self.cfg.depth.mode}",
        ]
        for line in lines:
            d.text((sx, sy), line, font=F_SMALL, fill=(200, 205, 210))
            sy += 22
        if res.status.view_blocked:
            d.text((sx, sy + 4), "View blocked", font=F_TEXT, fill=PRIORITY_RGB["SYSTEM"])
        # caption: what the user hears
        for t, kind, text in audio.events:
            if abs(t - world.t) < 1e-6 and kind in PRIORITY_RGB:
                self.caption = (text, kind, world.t + 2.5)
        d.rectangle([0, CAM_H, CAM_W, H], fill=(14, 16, 20))
        d.text((16, CAM_H + 8), "User hears:", font=F_SMALL, fill=(150, 155, 160))
        if self.caption and world.t <= self.caption[2]:
            text, kind, _ = self.caption
            col = PRIORITY_RGB[kind]
            d.rectangle([16, CAM_H + 30, 16 + 10, CAM_H + 66], fill=col)
            d.text((36, CAM_H + 32), f"\u201c{text.capitalize()}\u201d", font=F_CAP, fill=col)
        if res.beep is not None:
            side = "left" if res.beep.pan < -0.3 else ("right" if res.beep.pan > 0.3 else "centre")
            d.text((CAM_W - 260, CAM_H + 8),
                   f"beeping every {res.beep.interval_s:.2f} s ({side})", font=F_SMALL,
                   fill=PRIORITY_RGB["WARNING"])
        return np.asarray(img)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenes", nargs="*", default=DEMO_SCENES)
    ap.add_argument("--out", default="soundvision_demo.mp4")
    ap.add_argument("--config", default="config.yaml")
    args = ap.parse_args()
    if not shutil.which("ffmpeg"):
        print("ffmpeg is needed: https://ffmpeg.org/download.html")
        return 1

    overrides = {"detector": {"backend": "sim"}, "imu": {"enabled": False},
                 "buttons": {"enabled": False}, "system": {"log_alerts": False}}
    cfg = load_config(args.config if Path(args.config).exists() else None, overrides)
    camera = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    specs = SimSpecs.from_config(cfg)
    fps = specs.process_fps
    out = Frames(Path(args.out), fps)
    audio = OfflineAudio(cfg.audio, SR)

    def hold(img, seconds):
        for _ in range(int(seconds * fps)):
            out.add(img, out.silent())

    hold(card(["SoundVision v1", "Simulator demo"],
              ["Simulated with the real hardware specs:"] + specs.describe(cfg, camera)
              + ["Raspberry Pi 5 + AI HAT+ pipeline, same code as on the device."]), 6.0)

    all_scenes = scenarios()
    for name in args.scenes:
        sc = all_scenes[name]
        title = TITLES.get(name, name)
        hold(card([title], [sc.description]), 2.5)
        renderer = Renderer(cfg, camera)
        audio.reset()
        last = {"img": card([title], [])}

        def on_frame(world, pipe, frame, res, aud, _title=title, _r=renderer):
            last["img"] = _r.compose(world, pipe, frame, res, aud, _title)
            out.add(last["img"], aud.render(world.t, fps))

        run_scenario(name, load_config(args.config if Path(args.config).exists() else None, overrides),
                     echo=False, on_frame=on_frame, audio=audio)
        # hold the last frame while the last words finish
        audio.mixer.set_beep(None, 0.0)
        for _ in range(int(1.2 * fps)):
            out.add(last["img"], audio.render(None, fps))

    hold(card(["Simulation, not real-world results"],
              ["Geometry, timing and alert logic match the real hardware.",
               "Detection accuracy on real streets needs real testing."], accent=(100, 165, 255)), 4.0)
    out.finish()
    print(f"saved {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
