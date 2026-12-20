# Zing — handover for Claude Code

Two-wheeled balancing robot that carries boxes (evoBOT-inspired). Arms swing a full turn around the hip (front → over the top → behind → down between the legs). Goal: MuJoCo sim first, then build. Full brief: `docs/spec.md` (the source of truth; never invent a missing dimension — mark it ASSUMED and ask).

Owner preferences: smallest complete change (ponytail), think before coding / surgical edits (karpathy-guidelines). Hardware advice: recommend the part that won't need upgrading later.

## Layout
- `cad/zing_design.FCMacro` — builds the whole parametric model from the `Params` spreadsheet, runs all checks, writes `out/zing_report.txt`, renders (GUI only), `out/zing.FCStd` and the sim export in `sim/`. Edit Params in `out/zing.FCStd` and re-run: edited values are kept; **new defaults only apply to new param names** (see `oldvals` logic).
- `cad/run_zing.py` — runs the macro with a traceback log in `out/run_log.txt`. GUI: `exec(open("<repo>/cad/run_zing.py").read())` in the FreeCAD Python console. Headless: `cd <repo> && freecadcmd cad/run_zing.py`. Full run ≈ 5 min (swing check is the slow part).
- `beso/` — 2D plane-stress BESO (`beso.py`) + yoke-plate run (`run_plate.py` → `zing_beso.json` pockets, read by the macro).
- `sim/zing.xml` — MuJoCo model (generated; don't hand-edit — change the exporter at the end of the macro). `links.csv` mass/COM/inertia per link + joints. `test_zing.py` smoke tests (`pip install mujoco scipy`; `python sim/test_zing.py`).
- `out/` — last report, renders, FCStd.

Frame: mm in CAD, m in sim. X forward, Y left, Z up, origin = hip axis centre. Arm angle q: 0 forward, +90 up, ±180 behind, −90 down between legs. Sim `swing` hinge axis is (0,−1,0) so +q = up. Slide joints: 0 = pads open (face at Y=±70), +35 mm = closed; `slide_R` coupled to `slide_L` by an equality constraint (rack + pinion).

## Status (all from the last run)
- Swing −190…+190° every 10°, pads open/closed/holding 140 mm box: no collisions. Tightest: gear↔drum end wall 1.0 mm (from the spec's Y layout), hall post 1.5, yoke cap↔leg fairing 2.5.
- q=−90: skid 38 mm and box 30 mm above floor. Yoke parts ≥75.5 mm from hip axis. Drum (rounded square 108 mm, corner r30 → outer corner 63.9 mm) holds all contents.
- Mass 4.41 kg CAD / 4.42 kg sim (target <4.4; owner accepted ~4.46).
- Sim: loads; IMU/joint/rangefinder sensors OK. LQR balance (arms forward, no box) survives 80 N × 0.1 s pushes. Fixed-base full swing with 1 kg box peaks at 11.2 Nm (limit 11.8).

## Open issues — do these next, in order
1. **Box creeps in the grip (sim bug).** Fixed base, 17 N per pad, full swing 0→+190→−190→0 in 12 s: box ends 23.5 mm further out along the arm (+X in arm frame), no rotation, only pad contacts. Same result at friction 0.8 and 2.0, and at 10 N vs 17 N per pad (true slip starts at 6 N). Tried without effect: `noslip_iterations`, `cone="elliptic" impratio="10"`, condim 4 + stiffer solref, box-shaped pads (verify the regex in that test actually replaced the geom — unconfirmed). Note `solref="0.004 1"` is below 2·timestep and gets clamped. Suspects to check: rangefinder/pad site placement irrelevant; check whether the arm bodies themselves move along X (equality/slide constraint softness, armature 0.05, damping), whether `rel()` (box in arm_L frame) is the right measure, pad geom position vs box centre, and whether the creep scales with swing speed (dynamic) or time (static creep). Test with a box held at q=−90 for 10 s. Fix in the exporter, then regenerate.
2. **Swing position loop too soft:** exporter uses `kp="40"`; with the box held out the arm sags ~10°. Use ~300 (servo-like), keep `forcerange="-11.8 11.8"`.
3. **Balance while swinging with the box** (evoBOT's core behaviour): the equilibrium lean moves with q and payload → gain-schedule LQR over q (and box/no box), or train a policy. Reduced LQR state used so far: base x, pitch, yaw + their rates + wheel and swing rates (full state fails DARE: free box and y-drift are uncontrollable).
4. **Spec steps not done:** step 6 assembly checks (screwdriver access to every screw, battery removal path, parked pose with real geometry), step 7 export (STEP of assembly, one STL per printed part in print orientation).

## Decisions still open (ask the owner)
- Battery: 3S (11.1 V) is below the DDSM115's 12–24 V range. Recommended: 4S LiPo + 12 V ~10 A buck for the three ST3215 (max 14 V). Not yet in the model.
- Gears: 18T pinion sees ~29 MPa at 2×80 N (Lewis) → print gears in PA12/PA-CF. Gear is printed as one piece with the yoke plate (the 6806 seat r21 leaves no room for a bolt circle inside the r25.1 tooth root) — confirm with owner.
- Parked pose pad gap is 20.5 mm vs ~25 target: move `arm_pad_dist` 320→315 or accept.
- Swing servos need 1.1 Nm each = 112% of ST3215 rated (37% of stall): fine for swings, avoid long horizontal holds (carry overhead).
- Camera compute deferred ("simulation first"). Cameras: front in left leg head, rear in right leg head, tilted 15° down; 180° fisheye needed for full side coverage.

## ASSUMED values awaiting drawings / data
DDSM115 size (100×45) and bolt pattern (unknown — mount plate is a placeholder); boss flat read as an 8 mm chord. ST3215 mounting holes, shaft position (assumed 10 mm from one end), horn. Battery, electronics, camera, ToF sizes; masses of servos (60 g), electronics (80 g), wiring (60 g), sensors (35 g); 60 % of hub-motor mass rotating; 120° camera FOV; PETG infill 0.4 for non-solid parts.

## Gotchas
- FreeCAD booleans on finely faceted polygons can hang: build curved profiles from real arcs (see `rsq_solid`), not sampled points.
- OCC mass properties of BSpline pipe sweeps are very slow: cables are point masses in the export.
- Thin shells print solid (perimeters), so they're counted at 100 % density.

## Zing-Ming lock (Dec 2026)
Zing arm tips = tongues; Ming (sibling repo ../ming) = sockets; joined they are Mingle (../mingle). See docs/zing-ming-lock.md. cad/zing_design.FCMacro builds both robots (ROBOT="zing" or "ming").
