# Zing

Zing is a robot that balances on two wheels and carries boxes. Its arms turn a full circle around the hip: in front, over the top, behind, and down between the legs.

Its sister robot [Ming](https://github.com/sca7r/ming) has the same body. When a load is too heavy for one, the two lock together arm to arm and drive on four wheels as [Mingle](https://github.com/sca7r/mingle).

**[See them at work in your browser](https://sca7r.github.io/mingle/)**

<img src="out/zing_iso.png" alt="Zing with its arms stretched forward" width="420">

The robot is designed in FreeCAD and runs in the MuJoCo simulator. It has not been built yet.

## What it does

1. **Balances** while it drives, turns, stands on a ramp and swings a box.
2. **Picks up a box** by squeezing it between two pads, carries it, and puts it down or hands it to a person.
3. **Finds its way.** It maps a hall it has never seen, and later finds its own place on that map after being switched on.
4. **Drives around people** and stops at edges in the floor.
5. **Locks onto Ming** to carry up to 7 kg together.

## The robot

| | |
|---|---|
| Weight | 5.7 kg |
| Height | about 0.7 m with the arms raised halfway |
| Load | 1.5 kg |
| Wheels | two DDSM115 motors, built into the wheels |
| Steering | one STS3250 servo per wheel, 100° to each side |
| Arms | two STS3250 servos turn them, one ST3215 closes the pads |
| Eyes | three Orbbec Gemini 335 depth cameras, one Livox Mid-360 lidar |
| Other sensors | a motion sensor for balance, a distance sensor between the arms |
| Computers | Jetson Orin Nano for finding the way, ESP32 for balance |
| Battery | 6 cells, 24 V |

## Measured in simulation

| Test | Result |
|---|---|
| Push of 80 N for 0.1 s | stays upright |
| Full turn of the arms with a 1.5 kg box | box moves 4 mm in the grip |
| Mapping a building it had not seen, 93 m² | 89 m² mapped, no collision |
| Position error in that building | 6.5 cm typical, 19 cm at worst |

Three things don't work well yet: the route planner gives up at some doors, braking from 0.5 m/s takes 43 cm, and sitting down on the arm tips fails more often than it works. The [plan](docs/plan.md) lists all known limits.

## Try it

You need Python 3.12. Clone all three repos next to each other, because they use each other's files:

```bash
git clone https://github.com/sca7r/Zing.git zing
git clone https://github.com/sca7r/ming.git
git clone https://github.com/sca7r/mingle.git

cd zing
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt

python -m mujoco.viewer --mjcf=sim/zing.xml   # look at the robot
python sim/test_zing.py                       # balance, pushes, a full turn with a box
python sim/pick.py 5                          # pick up a box, five times
```

Finding the way also needs ROS 2 Jazzy with Nav2 and RTAB-Map. This maps a hall, then drives to four places in it:

```bash
nav/check.sh map 4
```

`../mingle/check.sh` runs the tests of all three repos. It takes about two minutes.

## Change the design

The whole robot is built by one file, `cad/zing_design.FCMacro`. Change a size there and run it with FreeCAD 1.x:

```bash
freecadcmd cad/run_zing.py
```

It rebuilds the robot, checks that nothing collides through the full turn of the arms, and writes the model for the simulator. This takes about five minutes.

## Folders

| Folder | Contents |
|---|---|
| `cad/` | The design of Zing and Ming |
| `sim/` | The simulated robot: balance, picking up, handing over |
| `nav/` | Map, position, route, floor edges |
| `rl/` | Setup for learning to balance by trial and error, not run yet |
| `beso/`, `fea/` | Making parts lighter, and strength calculations |
| `out/` | Pictures, the FreeCAD file and the check report |
| `docs/` | [First brief](docs/spec.md), [latest design](docs/cad-done.md), [plan and known limits](docs/plan.md) |
