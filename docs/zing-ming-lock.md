# Zing-Ming lock (squeeze bayonet)

Zing's arm tips carry the tongue, and Ming's arm tips carry the socket. The bodies are identical, and both robots come from `zing_design.FCMacro` (`ROBOT = "zing"` or `"ming"`).

- Tongue: a 6 mm 6061 flat bar (Z ±10) held in the beam tip by 2× M3, with a Ø4 steel dowel pressed through it near the tip that sticks out 4 mm (outboard).
- Socket (PETG, on Ming): a 6 mm lip with a cavity behind it. The mouth is 12.6 mm wide and has a 3 mm chamfer (±3 mm capture).
- Dock: both arms at q=0 and hips 2*lock_j = 712 mm apart. Zing's pads sit at lock_w=60 and Ming's at 66. The robots drive together, then Ming squeezes to 60, which slides the socket 6 mm and hooks the pin 3.7 mm behind the lip.
- The left and right joints mirror each other, so a locked Ming can't move sideways. Unlocking takes only Ming's squeeze (to 66), after which the robots drive apart. No motors are added: each robot still has 5.
- The macro report checks this under "dock": insert path, lock slide, pull-apart blocked and over-slide blocked.
- Open items: load-test a printed socket (bending goes through the PETG walls) and a tread sleeve. Set park_arm per robot (Zing 27.9°, Ming 18.6°); the Params sheet currently shares one value.

## Weight pass (Dec 2026)
- Leg tubes are now 25x25x1.5 6063 (was 2 mm wall), and the drum side walls are 2 mm (end walls stay 3 mm for the servo mounts).
- Leg clamps: BESO (`beso/run_clamp.py`) with the leg modelled bolted inside the socket, loads at 2x. It cuts 4 windows, and peak stress is about 5 MPa against about 50 MPa yield, so the clamps print with 5 walls + 40% gyroid instead of solid.

## CAD status (Dec 2026)
- The CAD is frozen. FreeCAD isn't installed on the VM, and from here on the work is simulation, RL and visual SLAM.
- Use these: `sim/zing.xml` and `sim/links.csv` (MuJoCo model, mass and inertia from CAD), plus `sim/meshes/`. Ming's equivalents are in the ming repo, and the final checks are in `out/*_report.txt`.
- The robot has a front and a rear camera on the hip (`cam_front`/`cam_rear` in the MJCF, 15° down, 120° FOV assumed), plus a forward ToF on the yoke (`tof_front`), two cliff ToFs and an IMU.
- If the geometry needs to change, edit `cad/zing_design.FCMacro` on a machine with FreeCAD (it detects Linux or Windows paths) and re-export the sim files.
