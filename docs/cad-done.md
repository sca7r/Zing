# CAD round of 23 Dec 2026: what changed, what is assumed

Built from `cad/zing_design.FCMacro`. Every check in `cad-changes.md` passes for Zing and Ming: tables at the end of `out/*_report.txt`.

## For the simulation
- `sim/zing.xml` and `sim/ming.xml` now contain the steering joints, three cameras and the lidar, with the names from `variant.py`. **Do not run `variant.robot()` on them: it would add a second steering joint.** Move its constants (FOV, NOISE, RGB ...) to where they are used, then delete the file.
- New bodies `steer_L`, `steer_R`; the wheels are their children. Actuator order: wheel_L, wheel_R, swing, steer_L, steer_R, squeeze. Address actuators by name.
- `cam_front`, `cam_front_R`: glass at X 45.0 (brief: 44.5). `cam_rear` and `lidar`: as in the brief.
- `tof_cliff_L/R` are gone. IMU site moved to (-2, 84.5, 21.5) mm: it is off the centre line.
- Collision shapes are simple: the turning leg part, camera, lidar and servo pod have no collision shape of their own.
- **Rule for the controller:** with pads open and the arm between -100 and -80 deg (hanging down), keep the steering within +-80 deg. Beyond that a wheel comes closer than 2 mm to an arm.
- `meshes*/net_carriage.stl` is the separate net part, in the hip frame of the robot. It is not in the XML.

## Moved or changed against the brief
- Steering servo: 45.2 mm long, the leg had 25 to 27 mm of room in front of the tube. It sits in a finned aluminium pod on the front of the leg (owner's sketch), driving 1:1 module-1 gears, 28 mm between axes.
- 32 mm bearings leave no room for a cover around them: the housing itself shows as a narrow bar in the leg's sides.
- Tube and wheel mount below the joint are one aluminium knuckle instead of two parts.
- Front glass 0.5 mm further forward: at X 44.5 a sharp-edged camera touches the tube.
- Leg window 26 wide instead of 30: the leg is 32.6 wide inside. The picture stays clear.
- Rear camera at the brief's place, behind a window that stands about 10 mm out of the drum's back instead of flush.
- Switch, USB and XT30 moved to Z -33 (owner). LED "eyes" removed: the rings on the legs do that job.
- Lidar plate 26 wide instead of 30, so it stays in the leg's shadow.
- Hip-tube holes moved from Y 22 to Y 52 and one enlarged: battery and computer now cover the old ones.
- The lidar also sees the drum and the other leg above the horizontal, and the cameras see the arms when these point forward or back. That cannot be avoided; mask it in software.

## Strength (CalculiX, knock of 134 N per wheel with side force at full grip)
| Part | Peak, MPa | Limit, MPa |
|---|---|---|
| Steering housing, 6061-T6 | 137 | 276 |
| Knuckle, 6061-T6, after BESO | 75 | 276 |
| Leg clamp, PETG | 26 | about 50 along the layers, less across them |
Bolts, fatigue, the bearings' fit and a real drop are not covered. The leg clamp gives about 1.3 mm in that knock.

## ASSUMED: measure or look up before making parts
Camera screw and lens places, camera edge radius 1 mm, camera plug; lidar plug and screw places; STS3250 horn, spline and mounting holes; computer mass and cooler; buck converter size; LED ring thickness; switch, USB and XT30 size; 6804 bearing mass; DDSM115 boss, hub cap diameter, tread depth and share of turning mass; fin size; wiring mass 60 g; sensor mass 15 g; IMU place. Retaining the gears on the servo splines is not designed: it needs the servo drawing.
Mass 5691 g (Zing) and 5647 g (Ming) sits only 9 g under Zing's 5700 g limit, so any of these can push it over.
