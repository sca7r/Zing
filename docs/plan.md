# Zing + Ming + Mingle: development plan

Two wheeled balancing robots carry loads on their own. On the command "mingle" they find each other, lock arm to arm and drive as one four-wheeled robot. Status (23 Dec 2026): phases 0 and 1 done; 3 works in simulation (200 of 200 docked, 187 at the first try); 5: position and map work in unseen buildings, the route planner still fails at some doors (see "Known limits and edge cases"); 2 and 4 wait for the training laptop; 6 is written, not tested with the current robot; 7 not started.

## What the hardware can and can't do
| Fact | Value | Source |
|---|---|---|
| Top speed | 1.30 m/s no-load on 6 cells, 0.61 m/s at rated rpm | DDSM115: 200 rpm at 18 V, rated 115 rpm; 50.35 mm wheel radius (the motor's own tyre) |
| Stairs | Not possible | Two wheels on fixed-length legs |
| Grip | Box slips below 7.4 N per pad (17 N available) | `sim/test_zing.py` (1.5 kg box, friction 1.0) |
| Mingle turning on the spot | 232° in 4 s, 0.09 Nm per wheel, hip up to 5.1 Nm | every wheel steers ±100°; `../mingle/sim/mingle.py` |

## Targets (ASSUMED, owner to confirm)
| | Zing / Ming | Mingle |
|---|---|---|
| Cruise / top speed | 0.6 / 1.0 m/s (capped at 0.6 for now: at 1.0 a push can no longer be caught, `sim/check_lean.py`) | 0.5 / 0.8 m/s |
| Payload | 1.5 kg | 7 kg |
| Hospital | smooth floor, 5° ramps, 10 mm door sills, people crossing | same |
| Warehouse | concrete, 10 mm joints, cables, dusty floor (friction 0.4) | same |
| Outdoors | paving, short grass, gravel, 10° slopes, 20 mm bumps | same |

## Phases
Each phase ends with a check that has to pass before the next one starts.

0. **Trustworthy sim. Done.** Box creep 47 → 4.3 mm per full swing, stiff swing servo. Check: `sim/test_zing.py` passes for both robots.
1. **Mingle model. Done.** Joined sim from the two robot files; stands, drives, drives sideways and turns on the spot with steered wheels. Check: `python ../mingle/sim/mingle.py`.
2. **RL for Zing and Ming.** One policy for both: they differ by 45 g, which randomisation covers.
   - In: IMU tilt and rates, wheel speeds, arm angle and rate, speed / turn / arm commands, last action. Nothing the real robot can't measure.
   - Out: wheel torques at 50-100 Hz, clipped to the motor's torque-speed curve. The arm follows its own command, so the policy learns to balance while the box swings.
   - Curriculum: flat → arm swings → box → pushes → ramps → sills and bumps → rough ground → low friction.
   - Randomise mass, centre of mass, friction, motor strength, delay (0-20 ms), sensor noise.
   - Baseline to beat: the existing LQR, gain-scheduled over arm angle. If it meets the target on flat floor, RL only has to earn its place on rough ground.
   - Check: in 1000 random trials per terrain, under 1 % falls and speed error under 0.1 m/s.
   - Also check: braking distance from 0.5 m/s, 43 cm by hand today; the driving planner (MPPI) assumes 16 cm, like a small car. The better the policy follows the commanded speed, the truer that simple model, so MPPI needs no balancing model of its own (owner, 23 Dec 2026).
   - **Everything the robot does with its body today is to be learned too (owner, 22 Dec 2026).** The hand-written controllers are the teacher at the start, the yardstick, and the fallback. In this order:
     1. Getting up from the resting pose (`sim/rest.py`): 40 of 40 by hand since the arms push off first (28 before).
     2. Balancing and driving with the arm swinging, pushes, a wheel stopped by an edge (3 cm at 0.5 m/s falls today).
     3. Picking and placing, handover: 20/20 and 15/15 by hand, so the policy must be at least as good, only faster or with odd loads.
     4. Contact while docking, then Mingle.
   - **Further requirements from the navigation tests (owner, 23 Dec 2026).** The hand-written numbers are the ones to beat:

     | The policy must | By hand today |
     |---|---|
     | brake quickly from 0.5 m/s | 43 cm; MPPI assumes 16 |
     | stay on the spot while turning, without steering back by position | wandered up to 22 cm |
     | do the same on a 4.7 deg ramp | 13 cm in a full turn |
     | catch itself after a push while driving | from 16 deg of lean at 0.5 m/s, 7 at 0.8, none at 1.0 |
     | cross a 3 cm edge at 0.5 m/s, or stop in front of it upright | falls |
     | swing 1.5 kg a full turn within the gear limit of 11.8 Nm | 11.75 Nm, no reserve |
     | tell the navigation what it can do now (braking distance, top speed), lower with a box or on a slippery floor | fixed numbers |
   - Not for RL: map, route, protocol, deciding whether a lock is closed, safety limits. These must be explainable, and they are measured, not guessed.
3. **Docking.** Robots meet face to face, balance, close the gap, and Ming squeezes to lock. A tag on each robot gives relative pose; the yoke ToF gives the last centimetres. The lock tolerates ±3 mm, the hardest requirement in the project. Check: over 95 % success in 200 sim trials with realistic sensor noise, with a safe back-off and retry.
4. **RL for Mingle.** Separate policy: four driven and steered wheels, two hips. Hard limit in training and in the controller: with pads open and arm at −100 to −80°, steering within ±80°. Check: as phase 2, plus hip torque within servo limits over a duty cycle, and a payload limit.
5. **Visual SLAM and navigation.** ROS 2 Jazzy, RTAB-Map, Nav2. Nav2 sends speed commands and the policies follow them. Run first on simulated camera images. Check: maps a sim warehouse and reaches 20 goals without a collision.
6. **Mission layer.** States: solo → pair → approach → lock → mingle → unlock. Check: one command takes both robots from carrying separately to driving joined and back.
7. **Hardware.** One robot balancing on a tether first, then the same order as above.

## How Zing and Ming communicate
- **Pairing:** each robot broadcasts its id, type (`tongue` or `socket`), battery and state. A pair is valid only if the types differ; both must accept before moving.
- **Fast link (control):** ESP-NOW between the two ESP32s, no router needed. Carries heartbeat, stance phase and the shared speed command.
- **Slow link (maps, missions):** Wi-Fi with ROS 2.
- **Joined:** Zing leads and Ming follows. Each still runs its own balance loop on its own sensors, so a late packet doesn't make either fall. Lost heartbeat: both stop. On four wheels Mingle stands unpowered at the wheels, but the hips must hold.
- **Lock confirmation:** squeeze position at 60 mm, then a gentle reverse tug before either robot trusts the joint.

## Known limits and edge cases (23 Dec 2026)
Measured in simulation. RL can't solve these: they belong to the map, the route or the tests.

**Open**
0. **Sitting down has to be tuned again.** With the CAD of 23 Dec 2026 `sim/rest.py` manages 12 of 40; most falls happen while braking on the arm tips. Mass and centre of mass have changed since it was tuned. The demo doesn't use it.
1. **The route planner gives up at some doors.** NavFn with A*: "a legal potential was found" but no path, 26 and 38 times in building 102 (doors 1.1 to 1.5 m), so 3 of 6 and 3 of 4 goals. Also in the demo hall: Zing drove into a dead end 0.75 m wide between two racks and found no plan out of it (8 goals of the exploration and both goals after it). Zing stays put, it doesn't crash. Cause not proven. Next step: NavFn with Dijkstra and Smac 2D on the same trips; the script is ready (`planners.py` in the session backup, not run yet).
2. **Drift over 0.5 m before Zing returns to a known place can't be corrected while mapping.** That limit is what keeps out look-alike places. Seen so far: 19 cm at most, in 93 m2. Much larger halls are untested.
3. **Look-alike places.** If neither lidar nor camera can decide, Zing drives on and looks again. Where the lidar can't decide, the camera now may, if the walls fit there too. Written after the live tests, checked only by itself: repeat hall 6 at (13.2, 9.3) and hall 3 at (14.0, 6.4).
4. **MPPI thinks Zing is a small car** (16 cm to brake instead of 43). `ease()` slows down before goals as a stopgap. Not yet compared: looking 3 s ahead instead of 2.5.
5. **28 s without any message to RTAB-Map**, once, in hall 8. Not seen since the messages go over UDP; cause not proven.
6. **The filter thinks it is more exact than it is** (its own uncertainty). RTAB-Map gets measured numbers instead (`SURE` in `nav/ego.py`).
7. Not tested: goals among walking people with this version, a changed hall (moved pallets), glass and shiny walls, several floors.

**How far the results carry**
- Unseen and with frozen settings: building 102 only (89 of 93 m2 explored, 0 collisions, position 6.5 cm typical, 19 at worst). Hall 10 was stopped halfway: 10 looks round, 59 m2, 0 collisions, 11 cm at worst. It still counts as unseen for the drive to goals.
- Used for tuning, so no longer a test: halls 1 to 9, buildings 101, 102 (route planner) and 197 to 199.
- All buildings are simulated and come from two generators written here. Only a real hall or public recordings of real robots can prove more.

## Problems to solve in hardware
1. ~~Cameras, computer~~ Decided: three depth cameras, a 3D lidar, a Jetson Orin Nano (`docs/cad-changes.md`).
2. **When joined, the two front camera pairs face each other.** Mingle navigates with the rear cameras and the lidars.
3. ~~Battery~~ Decided: 6 cells, charged to 24.0 V.
4. **Lock strength.** The printed socket needs a load test.

## Where things run
- This laptop (no GPU): models, tests, environments, docking logic, SLAM integration.
- Training laptop: RL only, needs an NVIDIA GPU. `rl/env.py` is written for Isaac Lab 3.0 with Newton and has not run yet.
