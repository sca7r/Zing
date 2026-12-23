# CAD brief: Zing and Ming, next design session

This file is meant to be handed to Claude Desktop on its own. It says what exists, what to change, the numbers, and how to check the result.
**Rule: never invent a missing dimension. Use the number here, mark it ASSUMED if it says so, and ask the owner where a part is still open.**

## Files: all in one flat folder, `D:\Projects\zing`
Replace older copies with these. No subfolders: that is how the macro looks for them on Windows.

| File | What it is |
|---|---|
| `zing_design.FCMacro` | Builds the whole model, checks it and exports it to the simulator. **All changes go in here**, not into the .FCStd by hand |
| `run_zing.py` | Starts the macro and writes errors to `run_log.txt` |
| `zing_beso.json` | Weight-saving pockets. **If it is missing, the macro builds without them and gives no warning** |
| `zing.FCStd` | The last model, with the `Params` spreadsheet |
| `../../mingle/docs/lock.md` | How the two robots lock together |
| `robot.py` | The simulation's version of the new parts: names and places for the export |
| `ming_design.FCMacro` | Goes in `D:\Projects\ming`. Starts the same macro for Ming |

**To run it**, in FreeCAD's Python console: `exec(open(r"D:\Projects\zing\run_zing.py").read())`. About 5 minutes. The report is `zing_report.txt`.
**Trap:** values already in the `Params` sheet win over new defaults in the macro. For every existing value that changes here (`wheel_d`, `wheel_w`, `floor_z`, `boss_d`) add a line like the one for `leg_wall` right after `oldvals` is filled, or the old number stays. Check it in the report.

## The robot in short
Two-wheeled balancing robot that carries boxes. Two legs, a horizontal beam (the "drum", with battery and electronics) between them, and two arms that swing a **full turn** round the hip. Zing and Ming are the same robot; only the arm tips differ (tongue and socket). Locked together arm to arm they form Mingle, a four-wheeled carrier.

**Axes:** millimetres. X forward, Y left, Z up. Origin = middle of the hip axis. Left leg = +Y; the right leg is its mirror image unless this file says otherwise.

| Existing part | Size and place |
|---|---|
| Hip tube | aluminium, 30 outside, 2 wall, 350 long, along Y |
| Drum | rounded square, 108 x 108, corner radius 30, from Y -105 to +105; sides 2 mm, end walls 3 mm. Its back is flat only for Z -24 to +24 |
| Leg tube | aluminium 25 x 25 x 1.5, centred on X 0, Y ±157.5. **This carries the load** |
| Leg clamp | holds the tube to the hip tube, down to Z -80 |
| Leg cover ("Fairing") | printed shell, 1.2 mm, Y 140 to 175 (32.6 inside), front face at X 45 near Z -80 and X 40 near Z -240. **Carries no load** |
| Wheel | hub motor DDSM115 (real drawing: change 9), axle at Z -370 |
| Battery | inside the drum, X -18 to 18, Z -45 to -17 |
| Arms | sweep everything between the legs from 78 mm to 382 mm from the hip axis. Nothing fixed may stick into that space |

## Parts chosen (owner's go, 22 Dec 2026)
| Part | Size, mm | Mass | Why this one |
|---|---|---|---|
| Depth camera with colour, 3x **Orbbec Gemini 335** | 90 x 25 x 30 | 97 g | depth 90 x 65 degrees plus colour 86 x 55, sold singly. Saw more floor than the two RealSense types we compared |
| Lidar **Livox Mid-360** | 65 x 65 x 60 | 265 g | 3D, needed because the robot leans; 6.5 W, 9-27 V |
| Computer **Jetson Orin Nano 8 GB on a small carrier** (Seeed reComputer Mini class, 88 x 56 x 17, 12-54 V) | keep free 95 x 63 x 34 | keep 250 g, ASSUMED with cooler | runs straight from the battery |
| Servo **Feetech STS3250** for arm swing (2x) and steering (2x) | 45.2 x 24.7 x 35, same as ST3215 | 74.5 g | 1.57 Nm continuous. Needed: 1.53 Nm to hold 1.5 kg level, 1.47 Nm on the steering when one wheel pulls fully. The ST3215 gives about 1.0 |
| Squeeze servo ST3215 | unchanged | 55 g | enough |
| Battery **6 cells, 2200 mAh, short pack** | 81 x 51 x 32 | 261 g | charge to 4.0 V per cell = 24.0 V, the motor's limit |
| Buck converter 24 V to 12 V, 10 A | 45 x 22 x 15 ASSUMED | in electronics | the servos take 12 V |

Loads: one robot up to **1.5 kg**, Mingle up to **7 kg**. Robot 5.5 kg, accepted.

## Change 1: three cameras, inside the body
| | Front left | Front right | Rear |
|---|---|---|---|
| Where | inside the left leg cover, in front of the leg tube | mirror image in the right leg | in the back of the drum |
| **Middle of the front glass** at X, Y, Z | 44.5, +161, **-130** | 44.5, -161, **-130** | -56, 0, **-10** |
| Position of the body | upright (90 mm along Z), about Z -175 to -85 | same | lying (90 mm along Y), Y -45 to +45 |
| Looks | forward, **13° outward** (left), level | forward, 13° outward (right), level | backward, **20° down** |

- Fixing: two M3 threads in the back (or the 1/4-20 in the bottom). **Take their places, the plug and the exact lens positions from Orbbec's STEP file**; the simulation puts every lens in the middle of the front glass.
- **The leg cover gets deeper**, smoothly over the whole leg, no bump: turned by 13°, the camera needs 34.8 mm front to back and 31.1 mm sideways. Between Z -80 and -220 make the front **6 mm deeper** (inside face about X 48 at Z -130). Y 140 to 175 stays: 32.6 inside. Spare after that: about 0.5 mm at the tube and at the glass, 0.7 mm on each side. If the real camera or its plug needs more, go deeper at the front, never on the inner side: the arms pass there.
- **Window** in front of all lenses and the projector: about 30 wide x 92 high in the leg, 92 wide x 30 high in the drum. Clear, flush, bevelled edges that stay out of the picture (90 x 65 degrees).
- Hold the camera on the aluminium **tube**, never on the thin cover. 0.3° of tilt was assumed for picking, so the part itself must fix the angle.
- **Rear camera:** no part of it further than 75 mm from the hip axis. The camera needs 37 mm of depth: about X -56 to -19, between Z -27 and +13. It passes 8 mm from the hip tube and 5 mm above the battery. Because it looks down, its upper front edge comes 6 mm out of the drum's flat back (X -54). Set it up to 6 mm further in to make it flush: then 6 mm to the tube and 2.6 mm to the battery are left. Report the final place, so that the simulation gets the same. Move the battery cable (now at X -40, Y 0) out of its way.
- USB-C plug on each camera: leave room for the plug and its bend.
- Remove the old small cameras `Cam_Front`, `Cam_Rear`, their windows in the leg heads and their cables, and the board `SBC_Cams`.
- Cables: from the leg pocket up past the clamp into the hip tube, then into the drum.

## Change 2: lidar on a real bracket
Livox Mid-360: 65 x 65, 60 high, 265 g. In the simulation it is a round body 65 mm across. It is too thick to go inside the 35 mm leg.
- Behind the **left** leg only, upright, centre at X -76.5, Y +175, Z -240. About 4 mm of air between lidar and cover.
- Bracket: a plate against the back of the cover, screwed **through the cover into the leg tube**, and a shelf under the lidar (its lower face at about Z -270). In the simulation: plate 30 x 72 x 4, shelf 3 thick, both ASSUMED.
- The part below Z -280 turns (change 3): lidar, bracket and cable must stay clear of it over the full ±100°.
- Nothing may stand in front of the lidar from 7° below to 52° above the horizontal, except the leg itself.

## Change 3: steering joint in each leg
- Vertical axis on the middle of the leg tube, joint at **Z -280**. Travel **±100°**. The wheel's centre is **40 mm further out** than this axis (Y ±197.5).
- **Split the whole leg there:** tube, cover and wheel mount below Z -280 turn with the wheel. In one piece the wheel cut 22 mm into the leg.
- Servo **STS3250** (45.2 x 24.7 x 35). Room for it: inside the cover between the camera and the joint, about Z -275 to -205, in front of the tube. On the left leg the lidar bracket is behind the tube, so keep the servo in front.
- **Bearings carry the wheel load**, not the servo shaft. Calculated for Mingle with 7 kg: 45 N per wheel at rest, 134 N in a knock (3x). With side force at full grip the joint sees 8 Nm at rest and **25 Nm in a knock**. Two ball bearings 20 x 32 x 7 (6804), their centres 25 mm apart, then carry 1000 N each; check that against the maker's static rating (about 2300 N).
- **Hollow shaft**, at least 10 mm free inside, for the motor cable: on the axis it only twists.
- The motor cable (175 mm long, with a plug) has to survive ±100° of twist: leave a loop, no sharp edge.

## Change 4: the motor's own tyre (owner's decision)
- **Remove the tread sleeve** (`Tread_L`, `Tread_R` and its Params). The DDSM115 comes with a rubber tyre, 100.7 mm across, with an arrow tread like a tractor's.
- Why: at steps of 15 to 90 mm at 0.5 m/s the robot fell 12 times in 30 with this tyre and 11 with the sleeve (simulated, grip 1.0, groove depth 2 mm ASSUMED). Worn smooth it fell 24 times: change the wheel before the grooves are gone.
- **The robot sits 4.2 mm lower than with the sleeve:** the axle stays at Z -370, the floor is at **-420.35**. In the macro: `floor_z` -420.35, and `FLOOR` no longer subtracts the sleeve (`- tb - tlg`). With the arms straight down the tips are 38 mm above the floor and a 140 mm box 30 mm, as the spec asks.

## Change 5: docking tags
Two printed 28 mm squares, 36 mm between their centres, one above the other on a flat plate 36.4 x 72 mm on the front of **each** leg, centre at X 49, Y ±158, Z -45 (so Z -81 to -9). Left and right carry different numbers. With two tags and two cameras, docking works 40 times out of 40. The camera window starts right below: keep them apart.

## Change 6: fewer distance sensors
- **Remove both sensors in the legs** (`tof_cliff_L`, `tof_cliff_R`) with their boards, windows and cables. They saw the floor only 13 cm ahead; Zing needs 43 cm to stop.
- **Keep the one between the arms** (`FrontToF` on the yoke): it tells whether a box is in the grip.
- Keep the Hall switch: the arm servo turns twice per arm turn, so on its own it can't tell front from back after switching on.
- Arm length stays as it is: the full swing comes first.

## Change 7: lights, beeper, net sensor
- **Light:** a ring with 8 colour LEDs (WS2812, 5 V, 32 outside, 18 inside, about 3.5 thick ASSUMED) on the outer face of each leg head, centred on the hip axis. The hub cap over it becomes milky and 5 deep (Y 175 to 180). Green = free or safe to touch, red = moving or keep off.
- **Beeper:** active 5 V type, 12 across, 9.5 high, inside the drum at its back, centre at Y -55, Z 0 (beside the rear camera), lying along X from about X -52 to -42, behind five 2 mm holes. Place ASSUMED: move it if the camera's plug needs the room.
- **Net sensor:** Hall switch (TI DRV5032 class, switches at 4.8 mT at the latest) under the top wall of the drum at **X 20, Y +55**, touching the wall from inside. The net carries a flat neodymium magnet (N42), 10 across x 3, straight above it, on **top** of its sheet. Distance magnet to sensor 8.6 mm: about 34 mT calculated; still 16 mT at 12 mm. Not under the sheet: when a body leans 5° the drum rises to 56 mm and would hit it. Not in the arms: no cable runs there.

## Change 8: lock
Ming docks with its pads at 65 mm instead of 66 (`lock_slide` 5 instead of 6 in the dock check; confirm that the hook still holds). The funnel stays.

## Change 9: wheel mount from the real drawing
Read from Waveshare's drawing (`DDSM115-details-size.jpg`; the round boss detail is small, so **check it on the real part**).
- Tyre 100.7 across, 43 wide; with the hub cap on the outside 50.5. Set `wheel_d` 100.7, `wheel_w` 43.
- **Our old model was wrong:** 15.2 mm is not the boss but the circle of the screws. The boss is **19 across, 15 long**. Its outer 8 mm have two flats, each 8 mm from the centre, 60° either side of the top screw, and a slot 6.5 wide at the bottom, where the cable leaves.
- Three **M2.5** screws on a **15.2 mm circle** (7.6 from the centre, 120° apart, one opposite the slot), threads 6 mm deep.
- Mount: pocket 19.1 wide, 8 mm deep with the same flats, so that the flats take the motor torque; screw holes 2.8. Turn the slot upward, so the cable goes straight into the leg.
- **Aluminium, not printed.** Calculated in a knock: 50 MPa on the pocket, about where PETG gives way; at rest 17 MPa. Worst screw 490 N of 1960 N allowed (8.8).

## Change 10: computer, battery, small boards in the drum
- **Computer** above the hip tube, in the middle: X -31.5 to 31.5, Y -47.5 to 47.5, Z 17 to 51. It fits between the swing servos (they start at Y ±66). Air holes in the drum's top and back for the cooler.
- **Battery** below the tube: X -25.5 to 25.5, Y -40.5 to 40.5, Z -49 to -17. It has to come out without removing the arms.
- The small boards (ESP32, servo driver, RS485, buck, IMU) lose their places above and beside the battery. Free: the back of both ends, X -50 to -10, beyond Y ±62. **The IMU stays screwed to something stiff near the hip tube**, away from the cooler's fan.

## Change 11: arm swing, 1.5 kg
- Two STS3250 in the old places (same case; check horn and holes against its drawing).
- Tooth stress (Lewis, module 1.5, 12 wide): 20 MPa while holding 1.5 kg level, **40 MPa at 12 Nm**, 65 MPa if the servos stall. So: **pinion in metal** (steel or aluminium, 18 teeth), wheel in PA-CF, and the software never asks for more than 12 Nm.

## Separate part: net carriage for Mingle
Plate 700 x 310, 1 mm sheet, about half open (25 mm mesh), 15 mm lip folded **up**, 0.4 kg. Its underside is 59 mm above the hip axes. Four saddles, 31 high, stand on the arm beams 180 mm from each hip, each with a 25 mm velcro strap; the load is tied down with ropes. A person puts it on after the robots lock and takes it off before they part. At 7 kg a strap carries 15 N and a rope 10 N in the simulation; test each to 150 N. Nothing fell off in 20 rides with 7 kg; the worst load moved 26 mm. The sheet is aluminium, so a magnet works through it. Two magnets, 10 x 3, glued **on top** of the sheet, each on a small solid patch without mesh: 14 mm from each short end, 55 mm off the middle line, on opposite sides. So it does not matter which way round the net is put on.

## Nothing is open any more, only these ASSUMED numbers
Measure or look them up before printing: cooler height and mass of the computer, buck converter size, LED ring thickness, groove depth of the tyre, boss details of the DDSM115, lens and screw places of the Gemini 335 and the Mid-360 (both makers offer STEP files). Three USB cameras plus the lidar's network cable must fit the computer's sockets; if not, plan a small USB hub next to it.

Not to be built yet: gripper pads that spin freely, so that a box always hangs upright.

## Checks: write them into the macro first, then build
Every check has a number. A picture is not a check. After any fix, run all of them again.

| Check | Must be |
|---|---|
| Arms -190° to +190°, every 10°, pads open, closed, holding the box | no contact, at least 1.0 mm |
| Steering -100° to +100°, every 5°, against leg, cover, lidar, bracket, camera | no contact, at least 2 mm |
| Fixed parts of the drum, distance from the hip axis | at most 75 mm |
| Each camera against tube, cover, clamp, servo, tag plate | at least 0.5 mm |
| Front glass of each camera | the place in change 1, ±0.5 mm; angle ±0.3° |
| Anything of the robot inside a camera's picture (90 x 65 degrees) | nothing |
| Lidar, 7° below to 52° above the horizontal | only the leg in the way |
| Computer space 95 x 63 x 34 | empty |
| Battery 81 x 51 x 32 plus strap | fits, comes out with the arms on |
| Screws in the wheel mount | 3 on a 15.2 mm circle, 120° apart |
| Tags | two of 28 mm, centres 36 mm apart, at X 49, Y ±158, Z -45 |
| Tongue and socket: wheels and hips when joined | hips 712 mm apart |
| Net sensor to magnet, net in place | 8.6 mm, ±1 |
| Body leaning 10° either way under the net | no contact with net or magnet |
| Loose or floating parts | none |
| Every screw | a screwdriver reaches it |
| Mass of one robot | 5.5 kg, ±0.2 |

## Finished when
- The macro's report says PASS for all of the above, for both robots.
- `sim/` is exported again for **both**. In the export, the steering joints, three cameras (`cam_front`, `cam_front_R`, `cam_rear`) and `lidar` get the same names and places as in `sim/robot.py`. After that, `robot.py` can go.
- There is a picture of the robot from the front, side and back.
