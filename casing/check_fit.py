"""Fit and printability checks for the casing, against models of the real parts.

    python casing/check_fit.py           # prints a report
    python casing/check_fit.py --stl     # also writes casing/stl/*.stl and casing/step/*.step

Checks:
  * nothing printed overlaps a component (Pi 5 and its ports, Active Cooler,
    AI HAT+ with the Hailo chip and the wires on the GPIO pins, camera,
    ultrasonic, IMU, switches);
  * the plugs reach their sockets (USB-C from the top, the USB audio adapter
    from the right);
  * the camera's whole 102 x 67 deg view (on its side) and the ultrasonic's
    60 deg beam miss the casing;
  * each part, laid on the bed the way it should be printed, has no
    overhang steeper than 45 deg that would need supports (small holes and
    short bridges excepted).
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import build_casing as B  # noqa: E402
from build123d import Pos, Rot, Polygon, extrude, export_stl, export_step, Plane  # noqa: E402

box, ux, uz = B.box, B.ux, B.uz


def bbox_board(bx0, bx1, by0, by1, y0, y1):
    return box(ux(bx0), ux(bx1), y0, y1, uz(by1), uz(by0))


# ======================================================================= components
def pi_stack():
    top, bot = B.PI_TOP, B.PI_SO
    parts = {}
    parts["pi_pcb"] = bbox_board(0, 85, 0, 56, bot, top)
    # top-side parts: [x0, x1, y0, y1, h] from the Pi 5 drawing / STEP
    tops = {
        "usbc": (6.80, 15.60, -1.35, 6.00, 3.20), "hdmi0": (22.50, 29.10, -1.70, 6.90, 3.40),
        "hdmi1": (35.90, 42.50, -1.70, 6.90, 3.40), "cam_disp": (47.19, 56.31, 0.70, 16.20, 4.10),
        "gpio": (7.08, 57.82, 49.96, 54.93, 8.56), "button": (-0.50, 3.05, 16.10, 20.70, 3.30),
        "pcie_fpc": (1.24, 5.40, 24.74, 35.24, 4.10), "ethernet": (66.37, 88.05, 2.22, 18.22, 13.88),
        "usb3": (70.47, 88.30, 21.74, 36.33, 16.42), "usb2": (70.33, 88.30, 39.67, 54.25, 16.42),
        "fan_hdr": (65.30, 69.70, 40.30, 47.70, 4.30),
    }
    for k, (x0, x1, y0, y1, h) in tops.items():
        parts["pi_" + k] = bbox_board(x0, x1, y0, y1, top, top + h)
    parts["pi_low_parts"] = bbox_board(0, 85, 0, 56, top, top + 3.0)     # chips, passives
    parts["pi_underside"] = bbox_board(0, 85, 0, 56, bot - 2.0, bot)
    for h in B.PI_HOLES:   # keep-out round each hole is free, the standoff sits there
        parts["pi_underside"] -= B.cyl_y(ux(h[0]), uz(h[1]), bot - 3, bot + 1, 8.8)
    for bx, by in [(3.5, 9.5), (61.5, 46.5)]:
        parts.setdefault("cooler_barbs", None)
        b = B.cyl_y(ux(bx), uz(by), bot - 3.0, bot, 3.6)
        parts["cooler_barbs"] = b if parts["cooler_barbs"] is None else parts["cooler_barbs"] + b
    parts["sd_card"] = bbox_board(-1.72, 14.0, 22.57, 33.57, bot - 1.4, bot - 0.3)
    parts["active_cooler"] = bbox_board(0.35, 64.24, 6.54, 49.65, top, top + 13.7)
    parts["pcie_ribbon_loop"] = bbox_board(-5.0, 0.0, 24.7, 35.3, top, B.HAT_Y1)
    for i, (bx, by) in enumerate(B.PI_HOLES):
        parts[f"hat_spacer{i}"] = B.cyl_y(ux(bx), uz(by), top, B.HAT_Y0, 5.0)
    parts["stack_header"] = bbox_board(7.08, 57.82, 49.96, 54.93, top, B.HAT_Y0)
    parts["hat_pcb"] = bbox_board(0, 65, 0, 56.5, B.HAT_Y0, B.HAT_Y1)
    parts["hat_parts"] = bbox_board(0, 65, 0, 56.5, B.HAT_Y1, B.HAT_Y1 + B.HAT_PARTS_H)
    hx0, hx1, hy0, hy1 = B.HAILO_BOX
    parts["hailo"] = bbox_board(hx0, hx1, hy0, hy1, B.HAT_Y1, B.HAT_Y1 + B.HAILO_H)
    parts["gpio_wires"] = bbox_board(7.08, 57.82, 49.96, 54.93, B.HAT_Y1, B.HAT_Y1 + B.GPIO_WIRE_H)
    return parts


def camera():
    c2u = B.cam_to_unit

    def cbox(cx0, cx1, cy0, cy1, cz0, cz1):
        pts = [c2u(x, y, z) for x in (cx0, cx1) for y in (cy0, cy1) for z in (cz0, cz1)]
        xs, ys, zs = zip(*pts)
        return box(min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))
    w, h, t = B.CAM_PCB
    lo = B.CAM_LENS_OFF
    parts = {
        "cam_pcb": cbox(-w / 2, w / 2, -h / 2, h / 2, 0, t),
        "cam_shield": cbox(-5.4, 5.4, lo - 5.4, lo + 5.4, 1.45, 7.02),
        "cam_rear_connector": cbox(-11.46, 11.46, 8.291 - 3.27, 8.291 + 3.27, -B.CAM_REAR, 0),
        "cam_underside_parts": cbox(-w / 2 + 1, w / 2 - 1, -h / 2 + 1, 5.0, -1.8, 0),
    }
    lx, lz = B.lens_xz()
    y_under = c2u(0, 0, 0)[1]
    parts["cam_barrel"] = B.cyl_y(lx, lz, y_under + 4.1, y_under + 6.7, 8.5) + \
        B.cone_y(lx, lz, y_under + 6.68, y_under + B.CAM_LENS_TOP, 8.5, 6.95)
    return parts


def ultrasonic():
    p = B.us_point
    body = [p(0, 0), p(-B.US_W, 0), p(-B.US_W, -B.US_T), p(0, -B.US_T)]
    parts = {"us_body": B.profile_yz(body, -B.US_L / 2, B.US_L / 2)}
    um = -B.US_W / 2
    tab = [p(um + 6, -B.US_T + 3.0), p(um - 6, -B.US_T + 3.0), p(um - 6, -B.US_T), p(um + 6, -B.US_T)]
    parts["us_tabs"] = B.profile_yz(tab, -B.US_TABS / 2, -B.US_L / 2) + B.profile_yz(tab, B.US_L / 2, B.US_TABS / 2)
    # two transducers, 19.5 rings, 37 apart (CHECK), standing 5.5 proud
    n, u = B.us_frame()
    tr = None
    for sx in (-18.5, 18.5):
        yc, zc = p(um, 0)
        d = Pos(sx, yc, zc) * Rot(-B.US_TILT, 0, 0) * Rot(-90, 0, 0) * B.Cylinder(9.75, B.US_PROUD, align=(B.Align.CENTER, B.Align.CENTER, B.Align.MIN))
        tr = d if tr is None else tr + d
    parts["us_transducers"] = tr
    # cable grommet in the middle of the upper long side
    gp = [p(0, -3.0), p(4.0, -3.0), p(4.0, -9.5), p(0, -9.5)]
    parts["us_grommet"] = B.profile_yz(gp, -5.5, 5.5)
    return parts


def small_parts():
    parts = {}
    ix, iz = ux(B.IMU_C[0]), uz(B.IMU_C[1])
    w, h = B.IMU_BOARD
    parts["imu_board"] = box(ix - w / 2, ix + w / 2, B.CAV_Y - 1.6 - 1.5, B.CAV_Y, iz - h / 2, iz + h / 2)
    parts["imu_pins"] = box(ix - 10.2, ix + 10.2, B.CAV_Y - 10.0, B.CAV_Y - 1.6, iz - h / 2 + 0.3, iz - h / 2 + 2.6)
    z_top_in = uz(B.CAV_BY[0])
    for i, bx in enumerate(B.BTN_BX):
        x = ux(bx)
        zt = z_top_in - B.CAP_FLANGE_T - B.BTN_GAP
        parts[f"switch{i}"] = box(x - 6, x + 6, B.BTN_Y - 6, B.BTN_Y + 6, zt - B.SW_BODY_H, zt)
        # four pins on a 12.5 x 5.0 grid at the sides, trimmed to 2 mm for soldering
        pins = None
        for px in (-6.25, 6.25):
            for py in (-2.5, 2.5):
                pin = box(x + px - 0.4, x + px + 0.4, B.BTN_Y + py - 0.5, B.BTN_Y + py + 0.5,
                          zt - B.SW_BODY_H - 2.0, zt - B.SW_BODY_H + 0.5)
                pins = pin if pins is None else pins + pin
        parts[f"switch{i}_pins"] = pins
        parts[f"switch{i}_actuator"] = B.cyl_z(x, B.BTN_Y, zt, zt + B.ACTUATOR_H, 3.5)
    return parts


def access_paths():
    """Plugs and fingers that must pass through the walls untouched."""
    top = B.PI_TOP
    a = {}
    a["usbc_plug"] = bbox_board(11.2 - 6.2, 11.2 + 6.2, -60, -1.35, top + 1.7 - 3.25, top + 1.7 + 3.25)
    for k, yc in (("usb3_plug", 29.035), ("usb2_plug", 46.96)):
        a[k] = bbox_board(88.30, 140, yc - 8.5, yc + 8.5, top - 0.5, top + 16.9)
    return a


def frustum(apex_center, axis, near_half, half_angles_deg, length, rot):
    """Rectangular view frustum: starts as a near_half-sized square at the
    lens, opens at the given half angles. Built along +Z, then placed."""
    ha, hb = (math.radians(a) for a in half_angles_deg)
    na = near_half
    fa, fb = na + length * math.tan(ha), na + length * math.tan(hb)
    from build123d import loft, Rectangle, Sketch
    s0 = Rectangle(2 * na, 2 * na)
    s1 = Pos(0, 0, length) * Rectangle(2 * fa, 2 * fb)
    solid = loft([s0, s1])
    return Pos(*apex_center) * rot * solid


def camera_view():
    lx, lz = B.lens_xz()
    y_glass = B.Y_FRONT - B.LENS_RECESS - 0.55
    # on its side: 67 deg across (X), 102 deg up-down (Z); +3 deg margin
    return frustum((lx, y_glass, lz), None, 2.8, (33.5 + 3, 51.0 + 3), 150.0, Rot(-90, 0, 0))


def ultrasonic_beam():
    p = B.us_point
    um = -B.US_W / 2
    yc, zc = p(um, B.US_PROUD)
    beams = None
    from build123d import Cone, Align
    half = math.radians(30 + 5)
    L = 150.0
    for sx in (-18.5, 18.5):
        c = Cone(9.75, 9.75 + L * math.tan(half), L, align=(Align.CENTER, Align.CENTER, Align.MIN))
        c = Pos(sx, yc, zc) * Rot(-B.US_TILT, 0, 0) * Rot(-90, 0, 0) * c
        beams = c if beams is None else beams + c
    return beams


# ======================================================================= orientation for printing
PRINT_ROT = {
    "chest_shell": Rot(-90, 0, 0),        # front face on the bed
    "chest_back": Rot(90, 0, 0),          # outside face on the bed
    "gopro_adapter": Rot(-90, 0, 0),      # base on the bed, fingers up
    "ultrasonic_cradle": Rot(0, -90, 0),  # standing on one end
    # caps: flange on the bed; with a stem (shorter switches) the button face goes on the bed
    "button_cap_round": Rot(180, 0, 0) if B.cap_has_stem() else Rot(0, 0, 0),
    "button_cap_square": Rot(180, 0, 0) if B.cap_has_stem() else Rot(0, 0, 0),
    "radar_pod": Rot(-90 - B.RD_WEDGE, 0, 0),   # radome face flat on the bed
    "radar_lid": Rot(0, 0, 0),            # standing on its lower edge, tunnel vertical
}


def to_bed(shape, rot):
    s = rot * shape
    bb = s.bounding_box()
    return Pos(-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * s


def overhang_report(stl_path, max_angle=45.0, ignore_small=12.0):
    """Area of down-facing surfaces steeper than max_angle (from vertical), not on the bed."""
    import numpy as np
    import trimesh
    m = trimesh.load_mesh(stl_path)
    nz = m.face_normals[:, 2]
    zmin = m.bounds[0][2]
    centres_z = m.triangles_center[:, 2]
    lim = -math.cos(math.radians(90 - max_angle))   # normal z below this = overhang
    bad = (nz < lim) & (centres_z > zmin + 0.25)
    area = float(m.area_faces[bad].sum())
    # group into connected patches, report patches bigger than ignore_small mm2
    patches = []
    if bad.any():
        sub = m.submesh([np.where(bad)[0]], append=True)
        for comp in sub.split(only_watertight=False):
            if comp.area > ignore_small:
                c = comp.centroid
                patches.append((round(comp.area, 1), tuple(round(v, 1) for v in c),
                                round(float(comp.bounds[1][0] - comp.bounds[0][0]), 1),
                                round(float(comp.bounds[1][1] - comp.bounds[0][1]), 1)))
    return area, sorted(patches, reverse=True)[:8], m.bounds


def main():
    write = "--stl" in sys.argv
    parts = B.build()
    comps = {}
    comps.update(pi_stack())
    comps.update(camera())
    comps.update(ultrasonic())
    comps.update(small_parts())
    paths = access_paths()
    chest_parts = ["chest_shell", "chest_back", "gopro_adapter", "ultrasonic_cradle",
                   "button_cap_round", "button_cap_square"]

    print("== Components against printed parts (overlap in mm3; 0 = fits)")
    worst = []
    for pn in chest_parts:
        for cn, c in comps.items():
            if c is None:
                continue
            v = (parts[pn] & c).volume
            if v > 0.05:
                worst.append((v, pn, cn))
    allowed = {("button_cap_round", "switch0"), ("button_cap_square", "switch1")}
    clashes = [w for w in worst if (w[1], w[2]) not in allowed]
    for v, pn, cn in sorted(clashes, reverse=True):
        print(f"  CLASH {pn:18s} x {cn:22s} {v:8.2f}")
    print("  none" if not clashes else "")

    print("== Components against each other")
    names = list(comps)
    pair_clash = []
    skip = {"pi_pcb", "pi_low_parts", "pi_underside", "hat_pcb"}  # parts sit on these by design
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if comps[a] is None or comps[b] is None:
                continue
            if a.startswith(("pi_", "hat_", "cooler", "sd_", "stack", "active", "pcie", "hailo", "gpio")) and \
               b.startswith(("pi_", "hat_", "cooler", "sd_", "stack", "active", "pcie", "hailo", "gpio")):
                continue     # the Pi stack's own parts touch by design
            if a.startswith("cam_") and b.startswith("cam_"):
                continue
            if a.startswith("us_") and b.startswith("us_"):
                continue
            if a.startswith(("imu", "switch")) and b.startswith(("imu", "switch")) and a[:4] == b[:4]:
                continue
            v = (comps[a] & comps[b]).volume
            if v > 0.05:
                pair_clash.append((v, a, b))
    for v, a, b in sorted(pair_clash, reverse=True):
        print(f"  CLASH {a:22s} x {b:22s} {v:8.2f}")
    print("  none" if not pair_clash else "")

    print("== Printed parts against each other")
    pc = []
    for i, a in enumerate(chest_parts):
        for b in chest_parts[i + 1:]:
            v = (parts[a] & parts[b]).volume
            if v > 0.05:
                pc.append((v, a, b))
    pod_lid = (parts["radar_pod"] & parts["radar_lid"]).volume
    if pod_lid > 0.05:
        pc.append((pod_lid, "radar_pod", "radar_lid"))
    for v, a, b in pc:
        print(f"  CLASH {a:18s} x {b:18s} {v:8.2f}")
    print("  none" if not pc else "")

    print("== Plugs reach their sockets")
    for k, pth in paths.items():
        v = sum((parts[pn] & pth).volume for pn in chest_parts)
        print(f"  {k:12s} {'clear' if v < 0.05 else f'BLOCKED {v:.1f} mm3'}")

    print("== Camera view and ultrasonic beam")
    view = camera_view()
    for pn in chest_parts:
        v = (parts[pn] & view).volume
        print(f"  camera view x {pn:18s} {'clear' if v < 0.05 else f'BLOCKED {v:.1f} mm3'}")
    v = (comps["us_body"] + comps["us_transducers"]) & view
    print(f"  camera view x ultrasonic sensor    {'clear' if v.volume < 0.05 else f'IN VIEW {v.volume:.1f} mm3'}")
    beam = ultrasonic_beam()
    for pn in chest_parts:
        v = (parts[pn] & beam).volume
        print(f"  ultrasonic beam (35 deg) x {pn:18s} {'clear' if v < 0.05 else f'IN BEAM {v:.1f} mm3'}")

    # outside size of the worn unit
    unit = parts["chest_shell"] + parts["chest_back"] + parts["gopro_adapter"] + parts["ultrasonic_cradle"] \
        + comps["us_body"] + comps["us_transducers"]
    bb = unit.bounding_box()
    print(f"== Worn unit outside: {bb.size.X:.0f} wide x {bb.size.Z:.0f} tall x {bb.size.Y:.0f} deep mm "
          f"(case body {B.OUT_W:.0f} x {B.OUT_H:.0f} x {B.Y_FRONT + B.BACK_T:.0f})")

    out_stl = HERE / "stl"
    out_step = HERE / "step"
    out_stl.mkdir(exist_ok=True)
    out_step.mkdir(exist_ok=True)
    print("== Printing (as laid on the bed)")
    total = 0.0
    for name, shape in parts.items():
        bed = to_bed(shape, PRINT_ROT[name])
        path = out_stl / f"{name}.stl"
        export_stl(bed, str(path), tolerance=0.02, angular_tolerance=0.15)
        area, patches, bounds = overhang_report(str(path))
        size = bounds[1] - bounds[0]
        grams = shape.volume / 1000 * 1.24
        total += grams
        print(f"  {name:18s} {size[0]:5.1f} x {size[1]:5.1f} x {size[2]:5.1f} mm, ~{grams:4.1f} g solid; "
              f"overhangs >45 deg: {area:6.1f} mm2")
        for pa in patches:
            print(f"      patch {pa[0]:6.1f} mm2 at {pa[1]} ({pa[2]} x {pa[3]})")
        if write:
            export_step(shape, str(out_step / f"{name}.step"))
    print(f"  total plastic if solid: ~{total:.0f} g (less with infill)")
    if write:
        from build123d import Compound
        export_step(Compound(list(parts.values())), str(out_step / "soundvision_casing_assembly.step"))
    return parts, comps


if __name__ == "__main__":
    main()
