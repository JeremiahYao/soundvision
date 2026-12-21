# SoundVision v1 casing

3D-printed casing for the chest unit (Raspberry Pi 5 + Active Cooler + AI HAT+,
Camera Module 3 Wide on its side, A02YYUW ultrasonic, GY-521 tilt sensor, two
buttons) and the rear radar pod (HLK-LD2450). The sensor angles come from the
simulator sweep (`tools/sweep_mount.py`): camera 16° down, ultrasonic 5° above
the camera, radar 5° up.

![assembled](pictures/1_assembled_front.png)

| File | What it is |
|---|---|
| `stl/*.stl` | Files to print, already laid on the bed the right way up (mm) |
| `step/*.step` | The same parts for Onshape/Fusion; `soundvision_casing_assembly.step` is all of them in place |
| `pictures/drawing.pdf` | One-page drawing with the main sizes |
| `build_casing.py` | The design itself (build123d). Change a number at the top and rebuild |
| `check_fit.py` | Checks every part against models of the real components, the camera's view, the ultrasonic beam, the plugs, and overhangs |
| `render.py`, `drawing.py` | Make the pictures |

Rebuild everything:

```
pip install build123d trimesh pyvista
python casing/check_fit.py --stl      # rebuild, check, write stl/ and step/
python casing/render.py               # pictures (on a machine without a screen: xvfb-run -a ...)
python casing/drawing.py
```

## Parts to print

| Part | Qty | Lay on the bed | Notes |
|---|---|---|---|
| `chest_shell` | 1 | front face down | 104 x 70 x 46 mm, the biggest print |
| `chest_back` | 1 | outside face down | Pi stack screws to it |
| `ultrasonic_cradle` | 1 | standing on one end | use a brim, it's 90 mm tall |
| `gopro_adapter` | 1 | base down | print this first and test it on the harness buckle |
| `button_cap_round`, `button_cap_square` | 1 each | button face down | 100% infill; the small stem points up |
| `radar_pod` | 1 | radome face down | |
| `radar_lid` | 1 | standing on its long edge | use a brim; the arrow on it points up when worn |

Settings: PLA, 0.2 mm layers, 4 walls, 25% infill. About 120 g of filament in
total. The parts print without supports, except that the shell's wall openings
(USB ports, power plug, buttons, radar cable, vents) may get supports if the
printer's software asks for them. The longest is the 36 mm USB-A opening. Nothing
inside the case needs support. Clean out the openings afterwards, especially the
button holes so the caps slide freely.

**Colour:** a light colour (white or light grey). PLA starts to soften at
about 55-60 °C, and a dark case in the Singapore sun gets much hotter than a
light one, with the Pi warming it from inside. Don't leave it in a car.

## Screws and nuts

| Qty | Screw | Where |
|---|---|---|
| 4 | M2.5 x 12 pan head | from outside the back plate into the AI HAT+ spacers (replace the four short screws under the Pi) |
| 4 | M3 x 12 flat head | back plate into the shell's corner columns |
| 4 + 4 | M3 x 10 flat head + M3 nuts | GoPro adapter (screws from inside the back plate, nuts in the adapter) |
| 2 + 2 | M3 x 10 + M3 nuts | ultrasonic cradle to the shell's bottom (screws from inside) |
| 2 + 2 | M3 x 10 + M3 nuts | ultrasonic tabs to the cradle (the slots fit any hole spacing from 67 to 82 mm) |
| 4 | M2 x 6 self-tapping | camera board |
| 2 | M3 x 10 | radar lid (they cut their own thread in the pod) |
| 1 | M5 thumbscrew | comes with the harness, on its quick-release buckle |

Also needed: the Raspberry Pi 5 camera cable (22-pin to 15-pin, 200 mm), a
1 m USB-C cable rated 3 A for the power bank, and 4 wires to the radar pod.

## Assembly order

1. Screw the GoPro adapter to the back plate (nuts into the hex pockets).
2. Fit the Active Cooler, the stacking header and the AI HAT+ as Raspberry Pi
   describes, but fix the Pi to the back plate with the four M2.5 x 12 screws
   from outside instead of the short screws under the Pi.
3. In the shell: camera on its four bosses (ribbon pointing to the wearer's
   left), GY-521 glued into its frame, the two switches slid in from the back
   (pins to the sides, trimmed to 2 mm, wires soldered on), caps dropped in
   from inside before the switches.
4. Ultrasonic in its cradle with the cable side up; cradle screwed under the
   shell; its plug goes in through the hole in the bottom.
5. Connect the camera ribbon (it can run over the top edge of the HAT to the
   CAM/DISP 0 connector). Solder the sensor and button wires onto the GPIO pins
   that stick up through the AI HAT+ (jumper plugs are too long to fit), then
   close with the four M3 x 12 screws, with TOP on the back plate upwards.
   The microSD card can only come out with the back plate off.
6. Radar pod: board in, 4 wires out of the hole in the bottom, then screw on
   the lid with its arrow pointing up. Thread the harness's back strap (the one
   down the spine) through the lid's tunnel first.
7. On the harness: slide the GoPro adapter's two fingers into the buckle's
   three, fit the thumbscrew, and tilt the unit until
   `tools/check_hardware.py imu` reads 16 deg (15-17 is fine), then tighten.
8. Check: `tools/check_hardware.py camera` (picture the right way up), `imu`,
   `ultrasonic`, `radar`.

## Harness

The chest strap mount (Taobao, 快拆马甲式胸带, option 单品款式) has a flat
plate on the sternum, two shoulder straps and one strap round the chest. The
plate comes with a GoPro-style quick-release buckle and M5 thumbscrew, and the
unit's GoPro adapter fits that buckle. The thumbscrew runs left to right, so
the hinge tilts the unit up and down. In the fit check the whole unit
stays in front of the hinge even at 36 deg to the plate, so it can't hit the
plate or the side buckle.

On the back, the two shoulder straps meet at a triangle between the shoulder
blades and one strap runs from it down the spine to the chest strap. The
radar pod goes on that strap, centred on the spine, just below the triangle.
Its lid's tunnel takes the strap running up-down.

Don't put the pod on a strap that runs at an angle: the radar would be turned
and its left/right readings would be wrong. The tunnel takes straps up to
40 mm wide and 4 mm thick; wrap a narrow strap with tape so the pod doesn't
swivel. The power bank pouch can go on the chest strap at the back.

The straps are elastic, so tighten them well: the unit is heavier than a
GoPro. After 10 minutes of walking, check the tilt again with
`tools/check_hardware.py imu`.

## Things to check on the real parts

These sizes weren't on a drawing; measure them before printing everything
(each is a number at the top of `build_casing.py`):

* **A02YYUW**: body 63.3 x 29.5 x 12.6 mm, transducers 5.5 mm proud, 84.1 mm
  over the tabs (`US_*`). If the tabs aren't on the back face, add a washer.
* **LD2450**: 44 x 15 mm, 1 mm board (`RD_BOARD`).
* **MJTP1212A**: 7.5 mm overall, from the bottom of the body to the top of the
  round actuator (body 4.0 + actuator 3.5, `SW_BODY_H`, `ACTUATOR_H`). The shell
  has room for switches up to 7.5 mm (`BTN_GAP`). If the lab's switches are
  shorter, set `ACTUATOR_H` to their overall height minus 4.0 and rebuild: only
  the caps change. They get a stem (`CAP_STEM_D`, keep it narrower than the
  switch's button) and print button face down. If the switches are taller than
  7.5 mm, the shell changes too.
* **GoPro fingers**: 2.9 mm thick with a 3.4 mm gap (`GP_T`, `GP_GAP`).
* **Radar aim**: the pod tilts the radar 5° up from the strap (`RD_WEDGE`).
  Backs lean, so check with `tools/check_hardware.py radar` on the wearer.
* **Harness strap width**: the strap tunnel takes straps up to 40 mm (`RD_STRAP`).
* **Buttons**: the holder is for 12 x 12 mm switches up to 7.5 mm tall, like
  the MJTP1212A. Measure the lab's switches before printing the shell: 12 x 12
  mm body, and the overall height from the bottom of the body to the top of the
  button. A different body size, or taller than 7.5 mm, means changing `SW`,
  `SW_BODY_H` or `BTN_GAP` before printing the shell.
* **GPIO wires**: there is 20.3 mm between the top of the AI HAT+ and the front
  wall (`GPIO_WIRE_H` reserves 18 mm of it). Wires soldered onto the GPIO pins
  fit with room for loops. Plugged jumper wires are too tight: the plug alone is
  14 mm long before the wire bends. **We solder them.** (To use jumper wires
  instead, set `CAV_Y = 48.0`: the case gets 4 mm deeper again.)
* **Radome**: the radar looks through 1.2 mm of plastic. Compare its range with
  and without the pod on the first test.

Other notes: the back plate fits only one way round (the Pi's USB ports face
the big opening on the wearer's right); "TOP" and an arrow are engraved on its
outside. The microSD card can only be swapped with the back plate off; the AI HAT+ is rated
for 0-50 °C around it, so for outdoor trials in strong sun PETG is safer than
PLA, and the top vents make the case splash-prone, not rainproof. Print time at
0.2 mm layers, 4 walls and 25 % infill was about 13 h 40 min in total on a
standard-speed printer (PrusaSlicer defaults), with the shell about 6 h 20 min;
the shell is now 6 mm taller, so expect roughly 14-15 h in total (slice it to
check). Give the radar lid a brim.

Room for wires: the inside is 6 mm deeper than the parts need (`WIRE_ROOM` in
`build_casing.py`), and the fit check keeps 18 mm above the AI HAT+ free for
the wires soldered to the GPIO pins. Loops of spare wire and the folded 20 cm
camera ribbon go in that space, between the AI HAT+ and the front wall. Tie the
loops with a small cable tie so they stay away from the edge of the AI HAT+,
where the cooler's fan draws air. The radar pod has 13 mm behind the board for
its connector and a loose bend in the wires.

## What the checks cover

`check_fit.py` builds simple models of the Pi 5 (ports and heights from the
official drawing and STEP), the Active Cooler, the AI HAT+ (Hailo chip,
parts, and 18 mm for wires and loops on the GPIO pins), the camera, ultrasonic, IMU and
switches, then confirms that:

* no printed part overlaps any component;
* the USB-C plug and a USB audio adapter reach their sockets;
* the camera's whole view (67 x 102°, plus 3° margin) and the ultrasonic's
  60° beam (plus 5° margin) miss the casing;
* no part has an unsupported overhang steeper than 45° (only short bridges
  over holes and slots).
