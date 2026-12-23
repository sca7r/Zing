> First brief. Where `docs/cad-changes.md` says something else (servos, battery, computer, cameras, tyre), that is newer and wins.

You are my CAD engineer. Build a parametric FreeCAD model of a two-wheeled
balancing robot that carries boxes (inspired by Fraunhofer evoBOT).
If you have FreeCAD tools connected, use them. Otherwise write one FreeCAD
Python macro (.FCMacro) that I can run, and fix it from the errors I paste back.

GOAL
About 0.7 m tall with arms raised 45 deg, about 4 kg, 1 kg payload. Cheap,
reliable, mostly 3D printed, few parts. Simulated in MuJoCo first, then built.

KEY FEATURE: the arms swing a full 360 deg around the hip like a skipping rope,
holding the box: front, over the top, behind, then down BETWEEN THE LEGS and
back to the front. So the legs are the outermost parts at the hip, and nothing
may join the two legs except the hip tube.

FRAME: mm. X forward, Y left, Z up. Origin = centre of hip axis (axis along Y).
Model pose: legs straight down, arms straight forward (+X).
Arm angle q: 0 = forward, +90 = up, 180 = behind, -90 = down between the legs.

MOVING PARTS (5 motors)
1-2. Left/right wheel: Waveshare DDSM115 hub motor
3-4. Arm swing: two ST3215 servos, one per side, each through 2:1 gears,
     both driving ONE shared yoke
5.   Squeeze: one ST3215, pinion + two racks, moves both arms symmetrically in Y

LAYOUT ALONG Y (each side, from the centre outward)
0-105 hip drum | 106-118 gear | 120-128 yoke plate | 128-140 cable gap |
140-175 leg clamp (leg centre 157.5) | 175-220 wheel (at the bottom only)

BOUGHT PARTS (model as simple placeholder solids)
- DDSM115: 765 g. ASSUMED 100 mm diameter x 45 mm wide, one-sided mount. Known
  mount: 15.2 mm round boss with 8 mm flat, M2.5 threads 6 mm deep. Bolt
  pattern is UNKNOWN: ask me for the manufacturer drawing before finalising.
- ST3215 servo: body 45.22 x 24.72 x 35 mm. Mounting holes, shaft position and
  horn are UNKNOWN: ask me for the drawing. Mass ASSUMED 60 g. ASSUME the shaft
  is 10 mm from one end of the body.
- 3S LiPo 2200 mAh: ASSUMED 110 x 36 x 28 mm, 190 g
- Electronics, ASSUMED sizes: ESP32 board 55x28x13, servo bus driver 45x35x15,
  RS485 module 45x15x10, IMU 25x20x5, 5 V buck converter 45x22x15
- Hip tube: 1 round aluminium tube, 30 mm outside, 2 mm wall, 350 long
- 2 thin bearings 6806 (30 x 42 x 7), one per yoke plate
- 2 steel rods, 8 mm diameter, 250 long; 4 LM8UU bearings (8x15x24)
- Legs: 2 aluminium square tubes, 25 x 25 x 2 mm
- Home sensor: small hall-effect switch + 5 mm magnet

A. BASE: HIP DRUM + TUBE + LEGS (one rigid link)
- The hip tube runs along the hip axis from leg to leg and carries all loads.
- Hip drum: cylinder on the hip axis, outside radius 70, 3 mm wall, Y -105 to
  +105. Two half-shells bolted together around the tube and through-bolted to
  it so they cannot turn. The upper half comes off for access.
- NOTHING on the drum may stick out past radius 70, including screw heads, the
  switch, fuse, battery plug and USB port. Recess them.
- One swing servo inside each end, shaft parallel to Y at X=-40.5, Z=0, facing
  out, body turned to run vertically, 18-tooth pinion outside the end wall.
- Battery below the tube in the middle, with a strap; electronics above it.
  IMU rigidly mounted near the centre, axes parallel to X/Y/Z.
- Each leg hangs from a strong printed clamp on the tube end, with a through-bolt
  so it cannot turn. The leg tube sits at least 40 mm deep in the clamp with two
  bolts. Hip axis to wheel axle = 370.
- Wheel cables run down the leg tubes and through the hip tube into the drum.
  Deburred or bushed cable holes.
- Printed wheel mount clamped and bolted to each leg end; wheels outboard.

B. YOKE (turns around the hip tube)
- Side plates 8 mm thick, inner faces at Y = +/-120, each on a 6806 bearing on
  the hip tube.
- A 36-tooth gear centred on the hip axis, bolted to the inner face of each
  plate, meshing with the servo pinion. Module 1.5, 12 mm face width, centre
  distance 40.5 with adjustable backlash (slotted servo mounts).
- The two rods run along Y between the plates at X=87, Z=+28 and Z=-28, with
  their ends not protruding past the plates.
- Centre bracket, max 60 wide in Y, clamps both rods at Y=0 and holds the
  squeeze servo on its forward side, shaft along X.
- Squeeze pinion: module 1, 24 teeth (pitch radius 12), between the two racks.
- Between the plates, nothing on the yoke is closer than 75 mm to the hip axis
  (the drum radius is 70).
- Travel: q from -190 to +190 deg. One full turn, then it must turn back. No
  hard stops on the swing: limits are in software.
- Squeeze servo cable: leaves the hip tube through a hole in the left cable gap
  (Y 128-140), winds loosely in a flat spiral like a clock spring, and attaches
  to the outer face of the left plate. Allow for +/-190 deg. Add a thin cover so
  it cannot catch on the leg.
- Home sensor on the drum end, magnet on the yoke plate, triggering at q = 0.

C. ARMS (left, mirrored right; each slides in Y)
- Carriage 30 wide in Y, one LM8UU on each rod. Use real ball bearings, not
  printed bushings: the long arm would make printed ones jam.
- Rack about 85 long, reaching past the pinion. Upper rack on one arm, lower on
  the other, so they move in opposite directions.
- Hollow beam, 20 wide in Y and about 40 tall, bolted to the carriage.
- Round pad, 70 diameter, centre 320 from the hip axis, facing inward:
  4 mm plate + 10 mm glued foam.
- Pad face travels Y = 35 to 70 per side (grips boxes 70-140 mm wide).
- Arm tip: rounded skid, radius 12, centre 370 from the hip axis. The robot
  rests on this when parked. Nothing on the arm goes past 382 from the hip axis.

LOADS (include a safety factor of 2 on printed parts)
- Arm swing: 4.4 Nm total at full reach with payload; about 80 N per gear tooth
- Squeeze: 17 N per pad, acting 233 mm from the rods
- Each wheel mount: 2 Nm motor torque, plus a 50 N side load. The side load also
  puts about 19 Nm of bending on the leg clamp and hip tube.

PRINTING
PETG, 0.4 mm nozzle, max part size 220 x 220 x 250. Minimum wall 3 mm, gears and
leg clamps solid. M3 screws with heat-set inserts: 3.4 mm clearance holes, 4.0 mm
insert holes (adjustable). Sliding clearance 0.3 mm. Fillet high-stress corners.
Print so that layers do not split under arm and clamp bending.

PARAMETERS
Put every dimension in a spreadsheet named Params (leg_length, arm_pad_dist,
wheel_d, drum_r ...) and drive the geometry from it. I will scale this later.
Motor sizes must be separate parameters, not multiplied by one scale factor.

ORDER: do one step, show me a picture and measurements, then wait for my OK.
1. Params + placeholders + simple block layout, with the full swing checked
2. Hip drum and tube   3. Leg clamps and wheel mounts   4. Yoke, gears, cable
5. Arms, pads, racks   6. Assembly checks   7. Export

CHECKS (report measured numbers and pass/fail)
- Swing q from -190 to +190 in 10 deg steps with legs vertical, with pads open,
  pads closed, and holding a 140 (Y) x 140 x 140 box centred on the pads: no
  collision with drum, legs, wheels or floor (floor is at Z = -420)
- At q = -90: arm tips clear the floor by about 38, the box by about 30
- Drum contents fit inside radius 67. The servo corners reach about 63.5, so
  check these carefully
- Parked pose: legs tilted 40 deg back from vertical, arms 29.7 deg forward from
  vertical. Hip axis about 333 above floor, wheels and both skids touch the
  floor, pads clear it by about 25
- Every screw can be reached with a screwdriver; battery removable
- Total mass, target under 4.4 kg without payload

EXPORT
- STEP of the full assembly
- One STL per printed part, in print orientation
- For simulation, one STL per moving link in the model pose, all sharing the
  hip origin: base (drum + tube + legs), wheel_L, wheel_R, yoke, arm_L, arm_R
- links.csv: mass, centre of mass and inertia of each link (about its centre of
  mass, kg and m), using real masses for bought parts; also each joint's
  position, axis and limits

Never invent a missing dimension: mark it ASSUMED and ask me. Start with step 1.