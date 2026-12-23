# Zing

Zing is a robot that balances on two wheels and carries boxes. Its arms turn a full circle around the hip: in front, over the top, behind, and down between the legs. It is designed in FreeCAD and runs in the MuJoCo simulator.

<img src="out/zing_iso.png" alt="Zing with its arms stretched forward" width="420">

Its sister robot [Ming](../ming) has the same body. The two can lock together arm to arm and drive on four wheels as [Mingle](../mingle).

| | |
|---|---|
| Weight | 5.7 kg |
| Height | about 0.7 m with the arms raised halfway |
| Load | 1.5 kg |
| Wheels | two DDSM115 motors, built into the wheels; each wheel also steers |
| Arms | two STS3250 servos turn them, one ST3215 squeezes the box |
| Sensors | three depth cameras, a 3D lidar (measures distances all round with a laser), a motion sensor, a distance sensor between the arms |
| Computer | Jetson Orin Nano for finding the way, ESP32 for balance |
| Battery | 6 cells, 24 V |

## What it does

- Balances while driving, turning, standing on a ramp and swinging a box.
- Picks up a box, puts it down, and hands it to a person.
- Builds a map of a hall and finds its own place on it after being switched on.
- Plans its way and drives around people.

## Try it

Keep `zing`, `ming` and `mingle` next to each other in one folder.

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt

python -m mujoco.viewer --mjcf=sim/zing.xml   # look at the robot
python sim/test_zing.py                       # balance, pushes, a full turn with a box
python sim/pick.py 5                          # pick up a box, five times
```

Finding the way needs ROS 2 Jazzy with Nav2 and RTAB-Map. This maps a hall, then drives to four places in it:

```bash
nav/check.sh map 4
```

`../mingle/check.sh` runs every test of the three repos in about two minutes.

To change the design, edit `cad/zing_design.FCMacro` and run it with FreeCAD 1.x. It rebuilds the robot, checks that nothing collides, and writes the files for the simulator.

```bash
freecadcmd cad/run_zing.py
```

## Folders

| Folder | Contents |
|---|---|
| `cad/` | The design, for both Zing and Ming |
| `sim/` | The simulated robot, balance, picking up, handing over |
| `nav/` | Map, position, route, floor edges |
| `rl/` | Setup for training the balance by trial and error |
| `beso/`, `fea/` | Making parts lighter, and strength calculations |
| `out/` | Pictures, the FreeCAD file and the check report |
| `docs/` | [First brief](docs/spec.md), [latest design](docs/cad-done.md), [plan](docs/plan.md) |
