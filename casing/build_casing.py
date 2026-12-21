"""SoundVision v1 casing: every printed part, built from the real part dimensions.

    pip install build123d
    python casing/build_casing.py          # writes casing/stl/*.stl and casing/step/*.step

Change a number below and run it again; every part updates.

Frame used everywhere (the chest unit as worn, wearer standing upright):
    X  to the wearer's right
    Y  forward (the way the camera looks)
    Z  up
    y = 0 is the inside face of the back plate. The unit is printed and
    assembled in this frame; the harness's GoPro-style mount sets the 16 deg tilt.

The Raspberry Pi 5 sits on the back plate with its top side facing forward,
the USB-C edge at the top, the GPIO header at the bottom and the USB/Ethernet
end on the wearer's right. Board coordinates (bx, by) follow the Pi 5
mechanical drawing: bx along the 85 mm edge towards USB/Ethernet, by along
the 56 mm edge from the USB-C edge towards the GPIO header.

Sources for the part sizes:
  Raspberry Pi 5 mechanical drawing and STEP (ports, heights, holes)
  Raspberry Pi AI HAT+ product brief (65 x 56.5 mm, 16 mm spacers)
  Raspberry Pi Camera Module 3 product brief (25 x 23.862 mm PCB, M2 holes
    21 x 12.5 mm, 12.4 mm tall for the Wide)
  DFRobot A02YYUW: 63.3 x 29.5 x 12.6 mm body, transducers 5.5 mm proud,
    84.1 mm over the mounting tabs (caliper-measured)
  Hi-Link HLK-LD2450 manual (15 x 44 mm module)
  APEM MJTP1212A (12 x 12 mm tactile switch, round actuator, 7.5 mm overall)
  GoPro-style 2-finger mount: 3 mm fingers, 3.1-3.3 mm gaps, M5 thumbscrew
Numbers marked CHECK were not on a drawing: measure the real part.
"""
from __future__ import annotations

import math
from pathlib import Path

from build123d import (Align, Axis, Box, Cone, Cylinder, Polygon, Pos, Rot,
                       RectangleRounded, Plane, Solid, Text, export_step, export_stl,
                       extrude)

HERE = Path(__file__).resolve().parent

# ---------------------------------------------------------------- general
WALL = 2.0          # side walls of the chest unit
FRONT_T = 2.0       # front wall (camera window)
BACK_T = 3.0        # back plate
FIT = 0.3           # clearance between printed parts that slide together
CORNER_R = 6.0      # rounding of the unit's outside corners

# Inside of the chest unit, in board coordinates (see the docstring).
CAV_BX = (-7.0, 93.0)    # left: PCIe ribbon loop + microSD; right: room for screw columns
CAV_BY = (-4.0, 62.0)    # top: USB-C/HDMI; bottom: screw columns under the USB ports
CAV_Y = 44.0             # inside depth, back plate to front wall (38 + 6 mm for wire loops)
WIRE_ROOM = CAV_Y - 38.0  # extra depth added for over-long wires and the camera ribbon fold
BX_C = (CAV_BX[0] + CAV_BX[1]) / 2   # 43.0
BY_C = (CAV_BY[0] + CAV_BY[1]) / 2   # 29.0
CAV_W = CAV_BX[1] - CAV_BX[0]        # 100
CAV_H = CAV_BY[1] - CAV_BY[0]        # 66
OUT_W = CAV_W + 2 * WALL             # 104
OUT_H = CAV_H + 2 * WALL             # 70
Y_FRONT = CAV_Y + FRONT_T            # 40, front outside face


def ux(bx: float) -> float:
    """Board x -> unit X."""
    return bx - BX_C


def uz(by: float) -> float:
    """Board y -> unit Z (by grows downwards)."""
    return BY_C - by


# ---------------------------------------------------------------- Pi 5 stack
PI_SO = 4.5              # standoff: clears underside parts (2.0) and cooler barbs (3.0)
PI_T = 1.6
PI_TOP = PI_SO + PI_T    # y of the PCB top face (6.1)
PI_HOLES = [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]
HAT_GAP = 16.0           # AI HAT+ spacers
HAT_T = 1.6
HAT_Y0 = PI_TOP + HAT_GAP            # 22.1
HAT_Y1 = HAT_Y0 + HAT_T              # 23.7
HAT_PARTS_H = 1.2                    # passives on the HAT (CHECK)
HAILO_H = 2.55                       # Hailo-8L package with its lid
HAILO_BOX = (21.0, 38.0, 18.0, 35.0)  # bx0, bx1, by0, by1 (CHECK, from the brief)
GPIO_WIRE_H = 18.0       # room above the HAT for wires soldered on the header, with loops

# ---------------------------------------------------------------- camera (CM3 Wide)
CAM_C = (72.0, 12.0)     # board centre in board coords (bx, by)
CAM_PCB = (25.0, 23.862, 1.12)
CAM_LENS_OFF = 2.469     # lens centre along the camera's own y (towards the connector)
CAM_LENS_TOP = 9.65      # lens top above the PCB underside
CAM_REAR = 2.75          # rear connector depth below the PCB underside
CAM_HOLES = [(-10.5, -9.931), (10.5, -9.931), (-10.5, 2.569), (10.5, 2.569)]
LENS_RECESS = 0.3        # lens top behind the front outside face
LENS_HOLE_D = 9.2
LENS_CSK_D = 15.0        # outer chamfer so the 120 deg view isn't clipped
CAM_BOSS_D = 4.4
CAM_SCREW_PILOT = 1.8    # M2 self-tapping

# ---------------------------------------------------------------- IMU (GY-521)
IMU_BOARD = (21.2, 16.2)
IMU_C = (8.0, 19.0)      # board coords, clear of the Hailo chip
IMU_FRAME_H = 2.5

# ---------------------------------------------------------------- buttons
SW = 12.0                # MJTP1212A body
SW_BODY_H = 4.0
BTN_BX = (24.0, 44.0)    # round, square
BTN_Y = 31.4 + WIRE_ROOM  # centre of the switch along Y (front part of the top wall)
CAP_D = 10.0             # round cap / square cap side
CAP_FLANGE = 13.0
CAP_FLANGE_T = 1.2
CAP_PROUD = 2.5          # how far the caps stand above the top wall
CAP_STEM_D = 3.0         # stem for shorter switches; keep it narrower than the switch's button
ACTUATOR_H = 2.0         # button above a 4.0 mm body. The lab's 12 x 12 mm buttons measure about
                         # 5.7 mm overall from a ruler photo; set to 6.0 so the cap's stem can never
                         # hold the button pressed (it travels only about 0.3 mm). The MJTP1212A is 7.5.
BTN_GAP = 3.6            # switch body top to cap flange underside: room for switches up to
                         # 7.5 mm overall. Shorter ones: set ACTUATOR_H and reprint only the caps
                         # (they get a stem). Taller ones: the shell changes too.

# ---------------------------------------------------------------- GoPro-style mount
GP_T = 2.9               # finger thickness (fits 3.1-3.3 gaps)
GP_GAP = 3.4             # gap between our two fingers (fits the 3.0 middle finger)
GP_R = 7.5               # finger end radius
GP_HOLE = 5.4            # M5 thumbscrew
GP_REACH = 9.5           # base face to hole centre
GP_BASE = (32.0, 5.0)    # square base side, thickness
GP_Z = -5.0              # mount centre height on the back (unit Z)
GP_SCREWS = 11.0         # M3 screws on a 22 mm square

# ---------------------------------------------------------------- ultrasonic (A02YYUW)
US_L = 63.3              # body length (X)
US_W = 29.46             # face height
US_T = 12.64             # body thickness behind the face
US_PROUD = 5.5           # transducers stand proud of the face
US_TABS = 84.14          # length over the mounting tabs
US_TILT = 5.0            # beam above the camera axis (11 deg below horizontal at 16 deg).
                         # Aimed higher, it reports door frames and walkway roofs as obstacles
                         # (sim scenarios doorway, covered_walkway).
US_CLR = 0.25
US_RAIL = 2.5
US_BACK = 3.0
US_PLATE_T = 3.0
US_LEN = 90.0            # cradle length along X
US_SCREW_X = 32.0
US_SCREW_Y = 20.0 + WIRE_ROOM  # cradle screws, y position

# ---------------------------------------------------------------- radar pod (LD2450)
RD_BOARD = (44.0, 15.0, 1.0)   # X, Z, thickness
RD_FRONT = 1.2           # plastic in front of the antennas (fine for 24 GHz)
RD_WALL = 1.6
RD_GAP = 1.0             # air between radome and antennas
RD_BACK_ROOM = 13.0      # components, connector and a loose wire bend behind the board
RD_WEDGE = 5.0           # aim above the strap plate's normal (CHECK on the wearer)
RD_STRAP = (42.0, 4.0)   # strap tunnel: width, thickness (straps up to 40 mm)


# ======================================================================= helpers
def box(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN,) * 3)


def cyl_y(x, z, y0, y1, d):
    """Cylinder along Y."""
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(d / 2, y1 - y0, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_z(x, y, z0, z1, d):
    return Pos(x, y, z0) * Cylinder(d / 2, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_x(y, z, x0, x1, d):
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(d / 2, x1 - x0, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cone_y(x, z, y_wide, y_narrow, d_wide, d_narrow):
    """Cone along Y from diameter d_wide at y_wide to d_narrow at y_narrow."""
    h = abs(y_wide - y_narrow)
    c = Cone(d_wide / 2, d_narrow / 2, h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    if y_narrow > y_wide:
        return Pos(x, y_wide, z) * Rot(-90, 0, 0) * c
    return Pos(x, y_wide, z) * Rot(90, 0, 0) * c


def slab_xz(w, h, y0, y1, r, cx=0.0, cz=0.0):
    """Rounded rectangle in X-Z, extruded along Y from y0 to y1."""
    s = Rot(-90, 0, 0) * extrude(RectangleRounded(w, h, r), y1 - y0, dir=(0, 0, 1))
    return Pos(cx, y0, cz) * s


def profile_yz(points, x0, x1):
    """Polygon given as (y, z) points, extruded along X from x0 to x1."""
    return Pos(x0, 0, 0) * extrude(Plane.YZ * Polygon(*points, align=None), x1 - x0, dir=(1, 0, 0))


# ======================================================================= chest unit
def column_rects():
    """Screw columns in the four inside corners, as (x0, x1, z0, z1)."""
    s = 6.0
    xl, xr = ux(CAV_BX[0]), ux(CAV_BX[1])
    zt, zb = uz(CAV_BY[0]), uz(CAV_BY[1])
    return [(xl, xl + s, zt - s, zt), (xr - s, xr, zt - s, zt),
            (xl, xl + s, zb, zb + s), (xr - s, xr, zb, zb + s)]


def column_centres():
    return [((x0 + x1) / 2, (z0 + z1) / 2) for x0, x1, z0, z1 in column_rects()]


def cam_to_unit(cx, cy, cz):
    """Camera-module coords (origin PCB underside centre, z = lens axis) -> unit.
    Turned on its side: the camera's +y (connector edge) points to the wearer's left."""
    X0, Z0 = ux(CAM_C[0]), uz(CAM_C[1])
    y_pcb_under = Y_FRONT - LENS_RECESS - CAM_LENS_TOP
    return (X0 - cy, y_pcb_under + cz, Z0 - cx)


def lens_xz():
    x, _, z = cam_to_unit(0, CAM_LENS_OFF, 0)
    return x, z


def switch_frame(bx):
    """Side walls and ledges that hold a 12 mm tactile switch under the top wall.
    The switch slides in from the back with its pins pointing to the sides and down."""
    x = ux(bx)
    z_top_in = uz(CAV_BY[0])
    z_flange_bot = z_top_in - CAP_FLANGE_T
    z_body_top = z_flange_bot - BTN_GAP
    z_body_bot = z_body_top - SW_BODY_H
    y0, y1 = BTN_Y - SW / 2 - 0.3, CAV_Y + 0.5
    half = SW / 2 + 0.2
    parts = []
    for sgn in (-1, 1):
        xa, xb = x + sgn * half, x + sgn * (half + 1.6)
        # side walls: stop short of the cap's flange and of the switch pins
        parts.append(box(min(xa, xb), max(xa, xb), y0, y1, z_body_bot + 1.0, z_flange_bot - 0.4))
        # ledge under the body, between the pin rows
        xi, xo = x + sgn * 3.2, x + sgn * 5.5
        parts.append(box(min(xi, xo), max(xi, xo), y0, y1, z_body_bot - 3.0, z_body_bot))
    return parts


def gp_screw_points():
    return [(sx * GP_SCREWS, GP_Z + sz * GP_SCREWS) for sx in (-1, 1) for sz in (-1, 1)]


def us_frame():
    """Unit vectors of the ultrasonic: n (out of the face) and u (up the face)."""
    a = math.radians(US_TILT)
    n = (math.cos(a), math.sin(a))      # (Y, Z)
    u = (-math.sin(a), math.cos(a))
    return n, u


def us_origin():
    """(Y, Z) of the face's top edge (u = 0, n = 0)."""
    n, u = us_frame()
    y0 = Y_FRONT + 0.5
    z_plate_bot = -OUT_H / 2 - US_PLATE_T
    # highest point of the frame is the upper rail's front corner (u = rail top, n = -1)
    top_u = US_CLR + US_RAIL
    dz = -1.0 * n[1] + top_u * u[1]
    return y0, z_plate_bot - dz


def us_point(uu, nn):
    n, u = us_frame()
    y0, z0 = us_origin()
    return (y0 + nn * n[0] + uu * u[0], z0 + nn * n[1] + uu * u[1])


def chest_shell():
    """Front + sides of the chest unit. Print it front face down, no supports."""
    outer = slab_xz(OUT_W, OUT_H, 0.0, Y_FRONT, CORNER_R)
    cavity = slab_xz(CAV_W, CAV_H, -1.0, CAV_Y, 3.0)
    shell = outer - cavity

    # screw columns in the corners, front wall to the back rim
    for x0, x1, z0, z1 in column_rects():
        shell += box(x0, x1, 0.0, CAV_Y, z0, z1)
    for x, z in column_centres():
        shell -= cyl_y(x, z, -1.0, 12.0, 2.6)          # M3 self-tapping, 12 deep

    # camera: window with an outer chamfer, and four M2 bosses
    lx, lz = lens_xz()
    shell -= cyl_y(lx, lz, CAV_Y - 1.0, Y_FRONT + 1.0, LENS_HOLE_D)
    shell -= cone_y(lx, lz, Y_FRONT + 0.01, Y_FRONT - (LENS_CSK_D - LENS_HOLE_D) / 2, LENS_CSK_D, LENS_HOLE_D)
    pcb_top_y = cam_to_unit(0, 0, CAM_PCB[2])[1]
    for hx, hy in CAM_HOLES:
        bx_, _, bz_ = cam_to_unit(hx, hy, 0)
        shell += cyl_y(bx_, bz_, pcb_top_y, CAV_Y + 0.5, CAM_BOSS_D)
        shell -= cyl_y(bx_, bz_, pcb_top_y - 1.0, CAV_Y - 0.6, CAM_SCREW_PILOT)

    # IMU: a shallow frame to glue the GY-521 into, open at the bottom for its pins
    ix, iz = ux(IMU_C[0]), uz(IMU_C[1])
    w, h = IMU_BOARD[0] + 0.4, IMU_BOARD[1] + 0.4
    fr = box(ix - w / 2 - 1.2, ix + w / 2 + 1.2, CAV_Y - IMU_FRAME_H, CAV_Y + 0.5, iz - h / 2, iz + h / 2 + 1.2)
    fr -= box(ix - w / 2, ix + w / 2, CAV_Y - IMU_FRAME_H - 1, CAV_Y + 1, iz - h / 2 - 1, iz + h / 2)
    shell += fr

    # buttons: cap holes in the top wall and rails for the switches
    z_top_in, z_top_out = uz(CAV_BY[0]), uz(CAV_BY[0]) + WALL
    for i, bx in enumerate(BTN_BX):
        for p in switch_frame(bx):
            shell += p
        x = ux(bx)
        if i == 0:
            shell -= cyl_z(x, BTN_Y, z_top_in - 1, z_top_out + 1, CAP_D + 0.5)
        else:
            shell -= box(x - (CAP_D + 0.5) / 2, x + (CAP_D + 0.5) / 2, BTN_Y - (CAP_D + 0.5) / 2,
                         BTN_Y + (CAP_D + 0.5) / 2, z_top_in - 1, z_top_out + 1)

    # USB-C power plug from the top
    x = ux(11.2)
    shell -= box(x - 7.0, x + 7.0, PI_TOP + 1.7 - 4.5, PI_TOP + 1.7 + 4.5, z_top_in - 1, z_top_out + 1)
    # radar cable out of the top, near the back
    shell -= cyl_z(ux(58.0), 6.0, z_top_in - 1, z_top_out + 1, 7.0)
    # vents in the top wall, between the power plug and the buttons
    for bx in range(22, 66, 5):
        shell -= box(ux(bx) - 1.2, ux(bx) + 1.2, 14.0, 23.0, z_top_in - 1, z_top_out + 1)
    for bx in range(66, 88, 5):
        shell -= box(ux(bx) - 1.2, ux(bx) + 1.2, 4.0, 24.0, z_top_in - 1, z_top_out + 1)

    # right wall: the USB ports, for the audio adapter
    xr_in, xr_out = ux(CAV_BX[1]), ux(CAV_BX[1]) + WALL
    shell -= box(xr_in - 1, xr_out + 1, 5.0, 24.0, uz(56.0), uz(20.0))
    # right wall vents beside the Ethernet jack
    for by in (5.0, 10.0, 15.0):
        shell -= box(xr_in - 1, xr_out + 1, 26.0, 36.0, uz(by) - 1.2, uz(by) + 1.2)

    # left wall: power button pinhole, status LED, vents
    xl_in, xl_out = ux(CAV_BX[0]), ux(CAV_BX[0]) - WALL
    shell -= cyl_x(PI_TOP + 1.65, uz(18.4), xl_out - 1, xl_in + 1, 3.0)
    shell -= cyl_x(PI_TOP + 0.8, uz(13.3), xl_out - 1, xl_in + 1, 2.5)
    for by in (40.0, 45.0, 50.0):
        shell -= box(xl_out - 1, xl_in + 1, 8.0, 30.0, uz(by) - 1.2, uz(by) + 1.2)

    # bottom wall: vents behind the ultrasonic cradle, cradle screws, sensor cable
    zb_in, zb_out = uz(CAV_BY[1]), uz(CAV_BY[1]) - WALL
    for bx in range(2, 86, 5):
        shell -= box(ux(bx) - 1.2, ux(bx) + 1.2, 4.0, 14.0, zb_out - 1, zb_in + 1)
    for sx in (-US_SCREW_X, US_SCREW_X):
        shell -= cyl_z(sx, US_SCREW_Y, zb_out - 1, zb_in + 1, 3.4)
    shell -= box(-7.0, 7.0, 29.5 + WIRE_ROOM, 37.5 + WIRE_ROOM, zb_out - 1, zb_in + 1)
    return shell


def chest_back():
    """Back plate: holds the Pi stack, closes the shell, takes the GoPro adapter.
    Print it outside face down."""
    plate = slab_xz(OUT_W, OUT_H, -BACK_T, 0.0, CORNER_R)

    # locating lip just inside the shell walls, notched round the screw columns
    lip_o = slab_xz(CAV_W - 2 * FIT, CAV_H - 2 * FIT, 0.0, 3.0, 2.7)
    lip_i = slab_xz(CAV_W - 2 * FIT - 3.2, CAV_H - 2 * FIT - 3.2, -1.0, 4.0, 1.5)
    lip = lip_o - lip_i
    for x0, x1, z0, z1 in column_rects():
        lip -= box(x0 - FIT - 0.5, x1 + FIT + 0.5, -1.0, 4.0, z0 - FIT - 0.5, z1 + FIT + 0.5)
    plate += lip

    # Pi standoffs; M2.5 x 12 screws from the outside into the HAT spacers
    for bx, by in PI_HOLES:
        x, z = ux(bx), uz(by)
        plate += cyl_y(x, z, 0.0, PI_SO, 6.0)
        plate -= cyl_y(x, z, -BACK_T - 1, PI_SO + 1, 2.8)
        plate -= cyl_y(x, z, -BACK_T - 1, -BACK_T + 1.6, 5.2)

    # corner screws into the shell columns (M3 flat head, from the outside)
    for x, z in column_centres():
        plate -= cyl_y(x, z, -BACK_T - 1, 1.0, 3.3)
        plate -= cone_y(x, z, -BACK_T - 0.01, -BACK_T + 1.7, 6.6, 3.0)

    # GoPro adapter screws (M3 flat head from the inside, nuts in the adapter)
    for x, z in gp_screw_points():
        plate -= cyl_y(x, z, -BACK_T - 1, 1.0, 3.3)
        plate -= cone_y(x, z, 0.01, -1.7, 6.6, 3.0)

    # "TOP" and an arrow on the outside: the plate fits only one way round
    # (the Pi's USB ports face the big opening on the wearer's right)
    depth = 0.6
    arrow = Polygon((0, 7), (-4.5, 1.5), (-1.6, 1.5), (-1.6, -4), (1.6, -4), (1.6, 1.5), (4.5, 1.5), align=None)
    # drawn in X-Y (y = up), turned so y -> Z and the depth goes into the plate
    mark = Pos(0, 16.0, 0) * extrude(arrow, depth + 0.01, dir=(0, 0, 1))
    mark += Pos(0, 26.5, 0) * extrude(Text("TOP", 6.0), depth + 0.01, dir=(0, 0, 1))
    plate -= Pos(0, -BACK_T + depth, 0) * Rot(90, 0, 0) * mark
    return plate


def gopro_adapter():
    """Two-finger GoPro-style mount for the harness buckle (M5 thumbscrew).
    Print it base down; the fingers stand up."""
    b, t = GP_BASE
    y_base0, y_base1 = -BACK_T - t, -BACK_T
    part = slab_xz(b, b, y_base0, y_base1, 3.0, cx=0.0, cz=GP_Z)
    for x, z in gp_screw_points():
        part -= cyl_y(x, z, y_base0 - 1, y_base1 + 1, 3.3)
        # hex nut pocket on the harness side
        part -= Pos(x, y_base0 - 0.01, z) * Rot(-90, 0, 0) * extrude(_hexagon(5.9), 2.6, dir=(0, 0, 1))
    y_hole = y_base0 - GP_REACH
    for sgn in (-1, 1):
        x0 = sgn * GP_GAP / 2
        x1 = sgn * (GP_GAP / 2 + GP_T)
        xa, xb = min(x0, x1), max(x0, x1)
        finger = box(xa, xb, y_hole, y_base0 + 0.5, GP_Z - GP_R, GP_Z + GP_R)
        finger += cyl_x(y_hole, GP_Z, xa, xb, 2 * GP_R)
        finger -= cyl_x(y_hole, GP_Z, xa - 1, xb + 1, GP_HOLE)
        part += finger
    return part


def _hexagon(af):
    r = af / math.sqrt(3)
    pts = [(r * math.cos(math.radians(30 + 60 * k)), r * math.sin(math.radians(30 + 60 * k))) for k in range(6)]
    return Polygon(*pts, align=None)


def ultrasonic_cradle():
    """Holds the A02YYUW under the unit, aimed US_TILT deg above the camera.
    Print it standing on one end (the long axis vertical), no supports."""
    p = us_point
    cl, rl, bk = US_CLR, US_RAIL, US_BACK
    n_back = -US_T - 0.2
    u_top_in, u_bot_in = cl, -US_W - cl
    u_top_out, u_bot_out = u_top_in + rl, u_bot_in - rl
    upper_rail = [p(u_top_in, -1.0), p(u_top_out, -1.0), p(u_top_out, n_back), p(u_top_in, n_back)]
    lower_rail = [p(u_bot_out, -1.0), p(u_bot_in, -1.0), p(u_bot_in, n_back), p(u_bot_out, n_back)]
    back = [p(u_top_out, n_back), p(u_bot_out, n_back), p(u_bot_out, n_back - bk), p(u_top_out, n_back - bk)]
    z_pb = -OUT_H / 2 - US_PLATE_T
    z_pt = -OUT_H / 2
    y_front = p(u_top_out, -1.0)[0]
    plate = [(US_SCREW_Y - 4.5, z_pt), (y_front, z_pt), (y_front, z_pb), (US_SCREW_Y - 4.5, z_pb)]
    # web joining the plate to the top of the rail and back plate
    web = [p(u_top_out, -1.0), p(u_top_out, n_back - bk), (p(u_top_out, n_back - bk)[0], z_pb), (y_front, z_pb)]

    x0, x1 = -US_LEN / 2, US_LEN / 2
    part = profile_yz(back, x0, x1) + profile_yz(plate, x0, x1) + profile_yz(web, x0, x1)
    part += profile_yz(upper_rail, x0, x1) + profile_yz(lower_rail, x0, x1)

    # cable notch in the upper rail (the cable leaves the middle of a long side; fit
    # the sensor with its cable side up)
    notch = [p(u_top_in - 0.5, 0.5), p(u_top_out + 8, 0.5), p(u_top_out + 8, n_back + 0.01), p(u_top_in - 0.5, n_back + 0.01)]
    # its far end is a 45 deg gable too (the cradle prints standing on its -X end)
    ny = [q[0] for q in notch]
    nz = [q[1] for q in notch]
    y0, y1 = min(ny), max(ny)
    roof = Polygon((-8.0, y0), (7.0, y0), (7.0 + (y1 - y0) / 2, (y0 + y1) / 2), (7.0, y1), (-8.0, y1), align=None)
    roof = Pos(0, 0, min(nz) - 1) * extrude(roof, max(nz) - min(nz) + 2, dir=(0, 0, 1))
    part -= profile_yz(notch, -7.0, 7.0 + (y1 - y0) / 2 + 1) & roof
    # cable channel up through the web and plate into the unit; its far end is a
    # 45 deg gable so it prints standing up without a bridge
    w0, w1 = 29.5 + WIRE_ROOM, 39.0 + WIRE_ROOM
    gable = Polygon((-7.0, w0), (7.0, w0), (11.75, (w0 + w1) / 2), (7.0, w1), (-7.0, w1), align=None)
    part -= Pos(0, 0, z_pb - 12.0) * extrude(gable, z_pt + 1 - (z_pb - 12.0), dir=(0, 0, 1))

    # tab slots through the back plate (M3 + nut, any hole spacing 67-82 mm)
    um = -US_W / 2
    slot = [p(um - 1.7, n_back + 1), p(um + 1.7, n_back + 1),
            p(um + 1.7, n_back - bk - 1), p(um - 1.7, n_back - bk - 1)]
    for xa, xb in ((33.5, 41.0), (-41.0, -33.5)):
        part -= profile_yz(slot, xa, xb)

    # screws into the unit's bottom wall, nuts from below
    for sx in (-US_SCREW_X, US_SCREW_X):
        part -= cyl_z(sx, US_SCREW_Y, z_pb - 1, z_pt + 1, 3.4)
        part -= Pos(sx, US_SCREW_Y, z_pb - 0.01) * extrude(_hexagon(5.9), 2.6, dir=(0, 0, 1))
    return part


def cap_stem_len() -> float:
    """Stem under the cap flange: stops just short of the switch's button."""
    return BTN_GAP - ACTUATOR_H - 0.05


def cap_has_stem() -> bool:
    return cap_stem_len() > 0.3


def button_cap(square: bool):
    """Printed cap: pokes 2.5 mm out of the top wall, flange inside, stem onto the switch."""
    stem_len = cap_stem_len()
    shaft_len = WALL + CAP_PROUD
    if square:
        shaft = box(-CAP_D / 2, CAP_D / 2, -CAP_D / 2, CAP_D / 2, 0, shaft_len)
        flange = box(-CAP_FLANGE / 2, CAP_FLANGE / 2, -CAP_FLANGE / 2, CAP_FLANGE / 2, -CAP_FLANGE_T, 0)
    else:
        shaft = cyl_z(0, 0, 0, shaft_len, CAP_D)
        flange = cyl_z(0, 0, -CAP_FLANGE_T, 0, CAP_FLANGE)
    if stem_len > 0.3:     # shorter switch: a stem reaches down to its button
        return shaft + flange + cyl_z(0, 0, -CAP_FLANGE_T - stem_len, -CAP_FLANGE_T, CAP_STEM_D)
    return shaft + flange


# ======================================================================= radar pod
def radar_pod():
    """Box for the LD2450, front (radome) facing away from the wearer.
    Returned in its own frame: X across, Z up, Y = away from the wearer, y=0 at the strap side.
    Print it radome face down."""
    iw, ih = RD_BOARD[0] + 0.6, RD_BOARD[1] + 0.6
    ow, oh = iw + 2 * RD_WALL, ih + 2 * RD_WALL
    depth_in = RD_GAP + RD_BOARD[2] + RD_BACK_ROOM
    # wedge: the radome's normal points RD_WEDGE above the strap plate's normal,
    # so the pod is thinner at the top
    d_bot = depth_in + RD_FRONT
    d_top = d_bot - oh * math.tan(math.radians(RD_WEDGE))

    def yf(z):
        """y of the radome's outside face at height z."""
        return d_bot + (z + oh / 2) / oh * (d_top - d_bot)

    side = [(0, -oh / 2), (yf(-oh / 2), -oh / 2), (yf(oh / 2), oh / 2), (0, oh / 2)]
    pod = profile_yz(side, -ow / 2, ow / 2)
    inner = [(-1, -ih / 2), (yf(-ih / 2) - RD_FRONT, -ih / 2), (yf(ih / 2) - RD_FRONT, ih / 2), (-1, ih / 2)]
    pod -= profile_yz(inner, -iw / 2, iw / 2)
    # board ledges along the long edges: the board rests RD_GAP behind the radome
    for za, zb in ((-ih / 2, -ih / 2 + 1.0), (ih / 2 - 1.0, ih / 2)):
        g = RD_FRONT + RD_GAP
        led = [(yf(za) - g, za), (yf(za) - RD_FRONT + 0.01, za), (yf(zb) - RD_FRONT + 0.01, zb), (yf(zb) - g, zb)]
        pod += profile_yz(led, -iw / 2, iw / 2)
    # screw ears for the lid, full depth so they print from the bed
    for sx in (-1, 1):
        xe = sx * (ow / 2 + 3.5)
        pod += profile_yz(side, xe - 3.5, xe + 3.5)
        pod -= cyl_y(xe, 0, -1, 7.0, 2.6)
    # cable exit at the bottom, near one end
    pod -= cyl_z(iw / 2 - 6.0, 4.0, -oh / 2 - 1, -ih / 2 + 1, 5.0)
    return pod, ow, oh


def radar_lid(ow, oh):
    """Closes the pod and carries the strap tunnel (straps up to 40 mm).
    Returned in the pod frame: the lid sits at y < 0."""
    t = 2.0
    lw = ow + 14.0
    lid = box(-lw / 2, lw / 2, -t, 0, -oh / 2, oh / 2)
    for sx in (-1, 1):
        lid -= cyl_y(sx * (ow / 2 + 3.5), 0, -t - 1, 1, 3.2)
    # strap tunnel behind the lid, strap running up-down
    sw, st = RD_STRAP
    tw = sw + 2 * 2.5
    tunnel = box(-tw / 2, tw / 2, -t - st - 2.0, -t, -oh / 2, oh / 2)
    tunnel -= box(-sw / 2, sw / 2, -t - st, -t + 0.01, -oh / 2 - 1, oh / 2 + 1)
    lid += tunnel
    # "UP" arrow on the outside of the tunnel
    arrow = Pos(0, -t - st - 2.0 + 0.01, 0) * Rot(90, 0, 0) * extrude(
        Polygon((0, 6), (-4, 1), (-1.5, 1), (-1.5, -5), (1.5, -5), (1.5, 1), (4, 1), align=None), 0.6, dir=(0, 0, 1))
    lid -= arrow
    return lid


# ======================================================================= build
def build():
    parts = {
        "chest_shell": chest_shell(),
        "chest_back": chest_back(),
        "gopro_adapter": gopro_adapter(),
        "ultrasonic_cradle": ultrasonic_cradle(),
        "button_cap_round": Pos(ux(BTN_BX[0]), BTN_Y, uz(CAV_BY[0])) * button_cap(False),
        "button_cap_square": Pos(ux(BTN_BX[1]), BTN_Y, uz(CAV_BY[0])) * button_cap(True),
    }
    pod, ow, oh = radar_pod()
    parts["radar_pod"] = pod
    parts["radar_lid"] = radar_lid(ow, oh)
    return parts


if __name__ == "__main__":
    import sys
    sys.path.insert(0, str(HERE))
    parts = build()
    for name, shape in parts.items():
        bb = shape.bounding_box()
        print(f"{name:20s} {bb.size.X:6.1f} x {bb.size.Y:6.1f} x {bb.size.Z:6.1f} mm  "
              f"{shape.volume / 1000:6.1f} cm3  valid={shape.is_valid}")
