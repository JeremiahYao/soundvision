"""One-page drawing of the chest unit: front, side and top views with the main sizes.

    xvfb-run -a python casing/drawing.py     # writes casing/pictures/drawing.png and .pdf
"""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pyvista as pv  # noqa: E402

import build_casing as B  # noqa: E402
import check_fit as C  # noqa: E402
import render as R  # noqa: E402

W, H = 1200, 1200
SCALE = 75.0          # half the view height in mm


def view(meshes, cam_pos, focal, up):
    p = pv.Plotter(off_screen=True, window_size=(W, H))
    p.set_background("white")
    p.enable_anti_aliasing("ssaa")
    for m, colour in meshes:
        p.add_mesh(m, color=colour, smooth_shading=False)
        p.add_mesh(m.extract_feature_edges(30), color="#3a3a3a", line_width=1.2)
    p.enable_parallel_projection()
    p.camera_position = [cam_pos, focal, up]
    p.camera.parallel_scale = SCALE
    img = p.screenshot(return_img=True)
    p.close()
    return img


def px(u, v, cu, cv):
    """World (screen-right u, screen-up v) in mm -> pixel."""
    s = H / (2 * SCALE)
    return W / 2 + (u - cu) * s, H / 2 - (v - cv) * s


def dim(ax, a, b, off, text, cu, cv, horizontal=True):
    """Dimension line between world points a and b (screen coords), offset by off mm."""
    if horizontal:
        y = a[1] + off
        p1, p2 = px(a[0], y, cu, cv), px(b[0], y, cu, cv)
        for x0, yy in ((a[0], a[1]), (b[0], b[1])):
            q0, q1 = px(x0, yy, cu, cv), px(x0, y + np.sign(off) * 2, cu, cv)
            ax.plot([q0[0], q1[0]], [q0[1], q1[1]], color="#1d4ed8", lw=0.7)
    else:
        x = a[0] + off
        p1, p2 = px(x, a[1], cu, cv), px(x, b[1], cu, cv)
        for xx, y0 in ((a[0], a[1]), (b[0], b[1])):
            q0, q1 = px(xx, y0, cu, cv), px(x + np.sign(off) * 2, y0, cu, cv)
            ax.plot([q0[0], q1[0]], [q0[1], q1[1]], color="#1d4ed8", lw=0.7)
    ax.annotate("", xy=p1, xytext=p2, arrowprops=dict(arrowstyle="<->", color="#1d4ed8", lw=1.0))
    mx, my = (p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2
    ax.text(mx, my, text, color="#1d4ed8", fontsize=9, ha="center", va="center",
            rotation=0 if horizontal else 90,
            bbox=dict(facecolor="white", edgecolor="none", pad=1.5))


def main():
    parts = B.build()
    comps = R.components()
    chest = ["chest_shell", "chest_back", "gopro_adapter", "ultrasonic_cradle", "button_cap_round", "button_cap_square"]
    meshes = [(R.mesh(parts[k], k), R.PLA) for k in chest]
    meshes += [(R.mesh(comps[k], k), R.COMP_COLOURS[k]) for k in ("us_body", "us_transducers", "us_tabs", "cam_barrel")]
    unit = parts["chest_shell"] + parts["chest_back"] + parts["gopro_adapter"] + parts["ultrasonic_cradle"] \
        + comps["us_body"] + comps["us_transducers"]
    bb = unit.bounding_box()
    zc = (bb.min.Z + bb.max.Z) / 2
    yc = (bb.min.Y + bb.max.Y) / 2

    front = view(meshes, (0, 400, zc), (0, 0, zc), (0, 0, 1))         # screen right = -X
    side = view(meshes, (400, yc, zc), (0, yc, zc), (0, 0, 1))        # screen right = +Y
    top = view(meshes, (0, yc, 400), (0, yc, 0), (0, 1, 0))           # screen right = +X, up = +Y

    fig = plt.figure(figsize=(16.5, 11.7))          # A3 landscape
    gs = fig.add_gridspec(2, 3, height_ratios=[1, 1], width_ratios=[1, 1, 1.05], hspace=0.08, wspace=0.04)

    ax = fig.add_subplot(gs[0, 0])
    ax.imshow(front)
    ax.set_title("Front (as others see it)", fontsize=11, loc="left")
    xr, xl = -B.OUT_W / 2, B.OUT_W / 2        # screen: u = -X
    dim(ax, (-xl, B.OUT_H / 2), (-xr, B.OUT_H / 2), 8, f"{B.OUT_W:.0f}", 0, zc)
    dim(ax, (-xl, bb.min.Z), (-xl, B.OUT_H / 2), -8, f"{bb.size.Z:.0f}", 0, zc, horizontal=False)
    dim(ax, (-xr, -B.OUT_H / 2), (-xr, B.OUT_H / 2), 8, f"{B.OUT_H:.0f}", 0, zc, horizontal=False)
    lx, lz = B.lens_xz()
    q = px(-lx, lz, 0, zc)
    ax.annotate("camera (on its side)", xy=q, xytext=(q[0] + 150, q[1] + 190), fontsize=9,
                arrowprops=dict(arrowstyle="->", color="#444"), color="#222")
    q = px(0, -55, 0, zc)
    ax.annotate(f"ultrasonic, {B.US_TILT:g}° above the camera", xy=q, xytext=(q[0] - 300, q[1] + 230), fontsize=9,
                arrowprops=dict(arrowstyle="->", color="#444"), color="#222")

    ax = fig.add_subplot(gs[0, 1])
    ax.imshow(side)
    ax.set_title("Right side (wearer's right): USB port for the earpiece adapter", fontsize=11, loc="left")
    dim(ax, (bb.min.Y, B.OUT_H / 2), (bb.max.Y, B.OUT_H / 2), 20, f"{bb.size.Y:.0f}", yc, zc)
    dim(ax, (-B.BACK_T, B.OUT_H / 2), (B.Y_FRONT, B.OUT_H / 2), 9, f"{B.Y_FRONT + B.BACK_T:.0f}", yc, zc)
    # beam directions
    p0 = px(B.Y_FRONT, lz, yc, zc)
    p1 = px(B.Y_FRONT + 18, lz, yc, zc)
    ax.annotate("", xy=p1, xytext=p0, arrowprops=dict(arrowstyle="->", color="#b91c1c", lw=1.4))
    ax.text(p0[0] + 10, p0[1] - 22, "camera axis", color="#b91c1c", fontsize=9, va="bottom")
    import math
    yu, zu = B.us_point(-B.US_W / 2, B.US_PROUD)
    a = math.radians(B.US_TILT)
    q0 = px(yu, zu, yc, zc)
    q1 = px(yu + 18 * math.cos(a), zu + 18 * math.sin(a), yc, zc)
    ax.annotate("", xy=q1, xytext=q0, arrowprops=dict(arrowstyle="->", color="#b91c1c", lw=1.4))
    ax.annotate(f"ultrasonic beam:\n{B.US_TILT:g}° above the camera axis", xy=q1, xytext=(W - 40, H - 120), color="#b91c1c",
                fontsize=9, ha="right", arrowprops=dict(arrowstyle="-", color="#b91c1c", lw=0.6))
    q = px(-14, B.GP_Z, yc, zc)
    ax.annotate("GoPro-style mount\n(M5 thumbscrew):\ntilt the unit to 16° down", xy=q,
                xytext=(40, H - 160), fontsize=9, arrowprops=dict(arrowstyle="->", color="#444"))

    ax = fig.add_subplot(gs[1, 0])
    ax.imshow(top)
    ax.set_title("Top: power cable, two buttons, radar cable, vents", fontsize=11, loc="left")
    dim(ax, (-B.OUT_W / 2, -B.BACK_T), (B.OUT_W / 2, -B.BACK_T), -30, f"{B.OUT_W:.0f}", 0, yc)
    for name, x, y in (("USB-C power", B.ux(11.2), B.PI_TOP + 1.7), ("round button", B.ux(B.BTN_BX[0]), B.BTN_Y),
                       ("square button", B.ux(B.BTN_BX[1]), B.BTN_Y), ("radar cable", B.ux(58.0), 6.0)):
        q = px(x, y, 0, yc)
        off = {"round button": (-230, -230), "square button": (40, -230)}.get(name, (-40, 230))
        ax.annotate(name, xy=q, xytext=(q[0] + off[0], q[1] + off[1]), fontsize=9,
                    arrowprops=dict(arrowstyle="->", color="#444"))
    q = px(0, -10, 0, yc)
    ax.text(q[0], q[1] + 330, "back (towards the chest)", ha="center", fontsize=9, color="#666")

    ax = fig.add_subplot(gs[1, 1])
    ax.imshow(plt.imread(str(R.OUT / "3_see_through.png")))
    ax.set_title("Inside (see-through)", fontsize=11, loc="left")

    ax = fig.add_subplot(gs[:, 2])
    ax.axis("off")
    rows = [
        ("Part", "Qty", "Print"),
        ("chest_shell", "1", "front face down"),
        ("chest_back", "1", "outside face down"),
        ("ultrasonic_cradle", "1", "standing on one end, brim"),
        ("gopro_adapter", "1", "base down"),
        ("button caps (round, square)", "2", "button face down" if B.cap_has_stem() else "flange down"),
        ("radar_pod", "1", "radome face down"),
        ("radar_lid", "1", "standing on its long edge, brim"),
    ]
    y = 0.98
    ax.text(0, y, "SoundVision v1: chest unit casing", fontsize=16, weight="bold", va="top")
    y -= 0.045
    ax.text(0, y, "All sizes in mm. Material: PLA, light colour. 0.2 mm layers, 4 walls, 25% infill,\n"
                  "supports only in the shell's wall openings. Every part checked against\n"
                  "models of the real components.",
            fontsize=10, va="top", color="#333")
    y -= 0.08
    for i, (a_, b_, c_) in enumerate(rows):
        w = "bold" if i == 0 else "normal"
        ax.text(0.0, y, a_, fontsize=10, weight=w, va="top")
        ax.text(0.55, y, b_, fontsize=10, weight=w, va="top")
        ax.text(0.66, y, c_, fontsize=10, weight=w, va="top")
        y -= 0.032
    y -= 0.02
    ax.text(0, y, "Screws and nuts", fontsize=12, weight="bold", va="top")
    y -= 0.035
    hw = [
        "4 x M2.5 x 12 pan head: back plate to the Pi + AI HAT+ spacers",
        "4 x M3 x 12 flat head: back plate to the shell",
        "4 x M3 x 10 flat head + 4 nuts: GoPro adapter",
        "2 x M3 x 10 + 2 nuts: ultrasonic cradle to the shell",
        "2 x M3 x 10 + 2 nuts: ultrasonic tabs (slots fit 67-82 mm hole spacing)",
        "4 x M2 x 6 self-tapping: camera",
        "2 x M3 x 10: radar lid (they cut their own thread in the pod)",
        "1 x M5 thumbscrew: comes with the harness",
    ]
    for line in hw:
        ax.text(0.0, y, line, fontsize=9.5, va="top")
        y -= 0.027
    y -= 0.02
    ax.text(0, y, "Sizes", fontsize=12, weight="bold", va="top")
    pod_bb = B.radar_pod()[0].bounding_box()
    y -= 0.035
    for line in [f"Case body {B.OUT_W:.0f} wide x {B.OUT_H:.0f} tall x {B.Y_FRONT + B.BACK_T:.0f} deep",
                 f"With the ultrasonic and mount: {bb.size.X:.0f} x {bb.size.Z:.0f} x {bb.size.Y:.0f}",
                 f"Radar pod: {pod_bb.size.X:.0f} x {pod_bb.size.Z:.0f} x {pod_bb.size.Y:.0f} (+ 8 mm strap tunnel); straps up to 40 mm",
                 f"Inside: {B.WIRE_ROOM:.0f} mm extra depth for wire loops and the camera ribbon fold",
                 "Camera window: lens on the front, 9.2 mm hole, chamfered to 15 mm",
                 f"Ultrasonic: aimed {B.US_TILT:g}° above the camera = {16 - B.US_TILT:g}° below level when worn at 16°",
                 "Radar: aimed 5° above the strap plate's normal"]:
        ax.text(0.0, y, line, fontsize=9.5, va="top")
        y -= 0.027
    y -= 0.02
    ax.text(0, y, "Check before printing everything", fontsize=12, weight="bold", va="top")
    y -= 0.035
    for line in ["Lab buttons: 12 x 12 mm, about 5.7 mm tall; caps set for up to 6.0 mm.",
                 "Measure the A02YYUW (body 63.3 x 29.5 x 12.6 assumed)",
                 "and the LD2450 (44 x 15 assumed).",
                 "Print the GoPro adapter first to test the fit on the harness buckle.",
                 "Source: casing/build_casing.py (build123d); change a number, rebuild."]:
        ax.text(0.0, y, line, fontsize=9.5, va="top", color="#333")
        y -= 0.027

    for a_ in fig.axes[:4]:
        a_.set_xticks([])
        a_.set_yticks([])
        for s in a_.spines.values():
            s.set_color("#cccccc")
    fig.savefig(str(R.OUT / "drawing.png"), dpi=110, bbox_inches="tight")
    fig.savefig(str(R.OUT / "drawing.pdf"), bbox_inches="tight")
    print("drawing written")


if __name__ == "__main__":
    main()
