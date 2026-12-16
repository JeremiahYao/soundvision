"""Pictures of the casing: assembled, see-through, exploded, and laid out for printing.

    xvfb-run -a python casing/render.py      # (xvfb-run only on a machine without a screen)
"""
from __future__ import annotations

import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import pyvista as pv  # noqa: E402
from build123d import Pos, export_stl  # noqa: E402

import build_casing as B  # noqa: E402
import check_fit as C  # noqa: E402

OUT = HERE / "pictures"
PLA = "#e9e6df"        # light PLA
PLA2 = "#cfd8e3"
TMP = Path(tempfile.mkdtemp())


def mesh(shape, name):
    p = TMP / f"{name}.stl"
    export_stl(shape, str(p), tolerance=0.03, angular_tolerance=0.2)
    return pv.read(str(p))


COMP_COLOURS = {
    "pi_pcb": "#1f6b3a", "hat_pcb": "#1f6b3a", "hat_parts": "#2b7d47", "hailo": "#8a9099",
    "active_cooler": "#b9bec6", "pi_ethernet": "#c9ccd1", "pi_usb3": "#3f6fb5", "pi_usb2": "#2b2f36",
    "pi_gpio": "#222222", "stack_header": "#222222", "cam_pcb": "#1f6b3a", "cam_shield": "#c0c4ca",
    "cam_barrel": "#111111", "cam_rear_connector": "#333333", "us_body": "#202226",
    "us_transducers": "#3a3d44", "us_tabs": "#202226", "us_grommet": "#111111", "imu_board": "#2a4fa8",
    "switch0": "#333333", "switch1": "#333333", "switch0_actuator": "#555555", "switch1_actuator": "#555555",
}


def components():
    comps = {}
    comps.update(C.pi_stack())
    comps.update(C.camera())
    comps.update(C.ultrasonic())
    comps.update(C.small_parts())
    keep = [k for k in COMP_COLOURS if k in comps and comps[k] is not None]
    return {k: comps[k] for k in keep}


def plotter(size=(1400, 1050)):
    p = pv.Plotter(off_screen=True, window_size=size)
    p.set_background("white")
    p.enable_anti_aliasing("ssaa")
    return p


def add(p, m, colour, opacity=1.0, edges=False):
    p.add_mesh(m, color=colour, opacity=opacity, smooth_shading=False, specular=0.15,
               show_edges=False)
    if edges:
        p.add_mesh(m.extract_feature_edges(25), color="#555555", line_width=1)


def camera_iso(p, pos, focal, up=(0, 0, 1), zoom=1.0):
    p.camera_position = [pos, focal, up]
    p.camera.zoom(zoom)


def main():
    OUT.mkdir(exist_ok=True)
    parts = B.build()
    comps = components()
    pm = {k: mesh(v, k) for k, v in parts.items()}
    cm = {k: mesh(v, k) for k, v in comps.items()}
    chest = ["chest_shell", "chest_back", "gopro_adapter", "ultrasonic_cradle", "button_cap_round", "button_cap_square"]
    sensor = ["us_body", "us_transducers", "us_tabs", "us_grommet"]

    # 1. assembled, seen from the front-right, a little above
    p = plotter()
    for k in chest:
        add(p, pm[k], PLA, edges=True)
    for k in sensor:
        add(p, cm[k], COMP_COLOURS[k])
    add(p, cm["cam_barrel"], COMP_COLOURS["cam_barrel"])
    camera_iso(p, (260, 330, 150), (0, 10, -20), zoom=1.25)
    p.screenshot(str(OUT / "1_assembled_front.png"))
    p.close()

    # 2. from behind: GoPro mount and screws
    p = plotter()
    for k in chest:
        add(p, pm[k], PLA, edges=True)
    for k in sensor:
        add(p, cm[k], COMP_COLOURS[k])
    camera_iso(p, (-230, -330, 120), (0, 10, -20), zoom=1.25)
    p.screenshot(str(OUT / "2_assembled_back.png"))
    p.close()

    # 3. see-through: everything inside
    p = plotter()
    add(p, pm["chest_shell"], PLA2, opacity=0.18)
    for k in ["chest_back", "gopro_adapter", "ultrasonic_cradle", "button_cap_round", "button_cap_square"]:
        add(p, pm[k], PLA, opacity=0.55)
    for k, m in cm.items():
        add(p, m, COMP_COLOURS[k])
    camera_iso(p, (250, 300, 170), (0, 15, -15), zoom=1.3)
    p.screenshot(str(OUT / "3_see_through.png"))
    p.close()

    # 4. exploded
    shift = {"chest_shell": (0, 45, 0), "chest_back": (0, -25, 0), "gopro_adapter": (0, -60, 0),
             "ultrasonic_cradle": (0, 70, -45), "button_cap_round": (0, 45, 40), "button_cap_square": (0, 45, 40)}
    pi_shift = (0, -25, 0)
    p = plotter((1500, 1100))
    for k in chest:
        add(p, pm[k].translate(shift[k], inplace=False), PLA, edges=True)
    for k, m in cm.items():
        if k.startswith("us_"):
            s = (0, 100, -45)
        elif k.startswith(("cam_", "imu", "switch")):
            s = shift["chest_shell"] if not k.startswith("switch") else (0, 45, 20)
        else:
            s = pi_shift
        add(p, m.translate(s, inplace=False), COMP_COLOURS[k])
    camera_iso(p, (430, 380, 170), (0, 20, -35), zoom=0.95)
    p.screenshot(str(OUT / "4_exploded.png"))
    p.close()

    # 5. laid out for printing
    p = plotter((1600, 900))
    xs = 0
    gap = 12
    for name in ["chest_shell", "chest_back", "ultrasonic_cradle", "gopro_adapter", "radar_pod", "radar_lid",
                 "button_cap_round", "button_cap_square"]:
        bed = C.to_bed(parts[name], C.PRINT_ROT[name])
        m = mesh(bed, name + "_bed")
        w = m.bounds[1] - m.bounds[0]
        m = m.translate((xs - m.bounds[0], 0, 0), inplace=False)
        add(p, m, PLA, edges=True)
        label = {"button_cap_round": "caps", "button_cap_square": ""}.get(name, name.replace("_", " "))
        p.add_point_labels([(xs + w / 2, -60, 0)], [label], font_size=14,
                           point_size=0, shape=None, text_color="#333333", always_visible=True)
        xs += w + gap
    plane = pv.Plane(center=(xs / 2, 0, -0.5), direction=(0, 0, 1), i_size=xs + 40, j_size=160)
    p.add_mesh(plane, color="#f1f1f1")
    p.enable_parallel_projection()
    camera_iso(p, (xs / 2, -420, 300), (xs / 2, -10, 0), zoom=1.0)
    p.camera.parallel_scale = xs * 0.30
    p.screenshot(str(OUT / "5_print_layout.png"))
    p.close()

    # 6. radar pod and lid
    pod, ow, oh = B.radar_pod()
    lid = B.radar_lid(ow, oh)
    board = B.box(-B.RD_BOARD[0] / 2, B.RD_BOARD[0] / 2, 9.0, 10.0, -B.RD_BOARD[1] / 2, B.RD_BOARD[1] / 2)
    p = plotter((1200, 900))
    add(p, mesh(pod, "pod_view"), PLA, opacity=0.5, edges=True)
    add(p, mesh(lid, "lid_view").translate((0, -12, 0), inplace=False), PLA, edges=True)
    add(p, mesh(board, "ld2450"), "#1f6b3a")
    camera_iso(p, (-120, -150, 80), (0, 0, 0), zoom=1.3)
    p.screenshot(str(OUT / "6_radar_pod.png"))
    p.close()
    print("pictures in", OUT)


if __name__ == "__main__":
    main()
