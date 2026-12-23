# Zing — handover for Claude Code

Two-wheeled balancing robot that carries boxes (evoBOT-inspired). Arms swing a full turn around the hip (front → over the top → behind → down between the legs). Goal: MuJoCo sim first, then build. Full brief: `docs/spec.md` (the source of truth; never invent a missing dimension — mark it ASSUMED and ask).

Owner preferences: smallest complete change (ponytail), think before coding / surgical edits (karpathy-guidelines). Hardware advice: recommend the part that won't need upgrading later.

## Layout
- `cad/zing_design.FCMacro` — builds the whole parametric model from the `Params` spreadsheet, runs all checks, writes `out/zing_report.txt`, renders (GUI only), `out/zing.FCStd` and the sim export in `sim/`. Edit Params in `out/zing.FCStd` and re-run: edited values are kept; **new defaults only apply to new param names** (see `oldvals` logic).
- `cad/run_zing.py` — runs the macro with a traceback log in `out/run_log.txt`. GUI: `exec(open("<repo>/cad/run_zing.py").read())` in the FreeCAD Python console. Headless: `cd <repo> && freecadcmd cad/run_zing.py`. Full run ≈ 5 min (swing check is the slow part).
- `beso/` — 2D plane-stress BESO (`beso.py`) + yoke-plate run (`run_plate.py` → `zing_beso.json` pockets, read by the macro).
- `sim/zing.xml` — MuJoCo model (generated; don't hand-edit — change the exporter at the end of the macro). `links.csv` mass/COM/inertia per link + joints. `test_zing.py` smoke tests (`pip install mujoco scipy`; `python sim/test_zing.py`).
- `sim/robot.py` — loads `zing.xml` / `ming.xml` for every simulation, adds names the programs look for (lidar body, tag plates, status lights) and holds the numbers of sensors and motors; its self-check compares them with the CAD's. `TYRE` there is the only place for the wheel radius (`rl/mdp.py` keeps a copy, `sim/feedback.py` checks it).
- `sim/control.py` balance, `feedback.py` sensors, `pick.py` box, `handover.py` person, `rest.py` resting pose.
- `nav/` — ROS 2: `sim_node.py` simulated robot, `ego.py` position (wheels + gyro + lidar, remembers scans by place), `wake.py` finds the place on a finished map by lidar and notices when lost, `steps.py` floor edges, `check_nav.py`, `mission.py`; `nav/check.sh map 4` runs it. `rl/` — training, not run yet.
- Checks: `../mingle/check.sh` runs all of them for the three repos (about 2 min); `../mingle/check.sh dock` only those with that word. zing/sim runs with `.venv`, the rest with the system's python3 and ROS sourced. Not included: `sim/rest.py` (fails), `../mingle/sim/check_load.py` (long), `rl/` (needs torch).
- Python is formatted with `ruff format` (120 characters, `ruff.toml`).
- `out/` — last report, renders, FCStd.

Frame: mm in CAD, m in sim. X forward, Y left, Z up, origin = hip axis centre. Arm angle q: 0 forward, +90 up, ±180 behind, −90 down between legs. Sim `swing` hinge axis is (0,−1,0) so +q = up. Slide joints: 0 = pads open (face at Y=±70), +35 mm = closed; `slide_R` coupled to `slide_L` by an equality constraint (rack + pinion).

Roadmap for Zing, Ming and Mingle, known limits and edge cases, RL requirements: `docs/plan.md`. `HALL=<n>` picks a random hall, `HALL=100` and up another kind of building (rooms, doors, corridor).

## Status of the CAD (23 Dec 2026, `docs/cad-done.md`: steering, cameras, lidar and battery are in it)
- Swing −190…+190° every 10°, pads open/closed/holding 140 mm box: no collisions. Tightest: gear↔drum end wall 1.0 mm (from the spec's Y layout), hall post 1.5, yoke cap↔leg fairing 2.5.
- q=−90: skid 38 mm and box 30 mm above floor. Yoke parts ≥75.5 mm from hip axis. Drum (rounded square 108 mm, corner r30 → outer corner 63.9 mm) holds all contents.
- Mass 5.69 kg Zing, 5.65 kg Ming.
- The lidar's housing is part of the body mesh: rays must not start inside it (`Sim.sensors` in `nav/sim_node.py`).
- `sim/rest.py` (sitting down) fails with this CAD, 12 of 40; see `docs/plan.md`.
- Sim: balances through 80 N × 0.1 s pushes. Full swing with the 1.5 kg box peaks at 11.74 Nm, at the limit of 11.8 that the gear teeth set (the STS3250 pair itself gives 19.6 locked; `ARM_STALL` in `robot.py`). 1.5 kg holds at 8 N per pad, slips at 6.

## Open issues — do these next, in order
1. ~~Box creeps in the grip~~ Fixed: MuJoCo averages `solref` over both geoms, so the box's default 0.02 softened every pad setting. Pads now have `priority="1" solref="0.004 1"`, with `cone="elliptic" impratio="10"`. 4.3 mm per full swing remains; it scales with timestep and speed (solver, not physics).
2. ~~Swing position loop too soft~~ Fixed: `kp="300" kv="6"`.
3. ~~Balance while swinging with the box~~ Done by hand-tuned control: `sim/control.py`, `sim/pick.py`. RL is to learn it later (`docs/plan.md`).
4. **Spec steps not done:** step 6 assembly checks (screwdriver access to every screw, battery removal path, parked pose with real geometry), step 7 export (STEP of assembly, one STL per printed part in print orientation).

## Decisions still open (ask the owner)
- ~~Battery~~ Decided: 6 cells (6S, 22.2 V), charged to 4.0 V per cell = 24.0 V, the motor's limit; 24 → 12 V buck converter for the servos.
- Gears: 18T pinion sees ~29 MPa at 2×80 N (Lewis) → print gears in PA12/PA-CF. Gear is printed as one piece with the yoke plate (the 6806 seat r21 leaves no room for a bolt circle inside the r25.1 tooth root) — confirm with owner.
- Parked pose pad gap is 20.5 mm vs ~25 target: move `arm_pad_dist` 320→315 or accept.
- ~~Swing servos~~ Decided: Feetech STS3250 for swing (2×) and steering (2×), ST3215 stays for the squeeze. Payload 1.5 kg per robot, 7 kg for Mingle.
- ~~Cameras, computer~~ Decided: 3× Orbbec Gemini 335, Livox Mid-360, Jetson Orin Nano. Sizes and places: `docs/cad-changes.md`, which wins over anything older here.

## ASSUMED values awaiting drawings / data
DDSM115 size (100×45) and bolt pattern (unknown — mount plate is a placeholder); boss flat read as an 8 mm chord. ST3215 mounting holes, shaft position (assumed 10 mm from one end), horn. Battery, electronics, camera, ToF sizes; masses of servos (60 g), electronics (80 g), wiring (60 g), sensors (35 g); 60 % of hub-motor mass rotating; 120° camera FOV; PETG infill 0.4 for non-solid parts.

## Gotchas
- **Steering rule (owner, 23 Dec 2026):** pads open and arm hanging down (swing −100 to −80°): keep the steering within ±80°, or a wheel comes closer than 2 mm to an arm. The joint itself allows ±100°, so new controllers and RL must respect it. `npm test` in `../mingle/web` checks every recording.
- The CAD models already have steering, cameras and lidar: never add them again (owner, 23 Dec 2026). `robot.load()` only adds names for lidar, tags and lights, without mass, joints or motors.
- FreeCAD booleans on finely faceted polygons can hang: build curved profiles from real arcs (see `rsq_solid`), not sampled points.
- OCC mass properties of BSpline pipe sweeps are very slow: cables are point masses in the export.
- Thin shells print solid (perimeters), so they're counted at 100 % density.

## Zing-Ming lock (Dec 2026)
Zing arm tips = tongues; Ming (sibling repo ../ming) = sockets; joined they are Mingle (../mingle). See ../mingle/docs/lock.md. cad/zing_design.FCMacro builds both robots (ROBOT="zing" or "ming").
