# Zing

Zing is a robot that balances on two wheels and carries boxes. Its arms turn a full circle around the hip: in front, over the top, behind, and down between the legs.

Its sister robot [Ming](https://github.com/sca7r/ming) has the same body. When a load is too heavy for one, the two lock together arm to arm and drive on four wheels as [Mingle](https://github.com/sca7r/mingle).

**[See them at work in your browser](https://sca7r.github.io/mingle/)**

<p align="center">
  <img src="out/zing.webp" alt="Zing on its two wheels, holding a box between its arms" width="49%">
  <img src="out/zing_back.webp" alt="Zing from behind" width="49%">
</p>

The robot is designed in FreeCAD and runs in the MuJoCo simulator. It has not been built yet.

## Who is steering?

Nobody. Zing works it out alone:

- **Where am I?** It compares its map with what its cameras, laser scanner, sense of balance and wheels report. The simulator knows the exact answer, but keeps it to itself.
- **Which way?** It plans its own route and drives around people and around Ming. Nobody warns it about the people.
- **Which box?** It and Ming tell each other by radio how long they would need. The faster one goes. No meetings.
- **Will it hold?** It knows the moves for balancing and gripping, but physics decides how it ends. It can fall over or drop the box, and then the recording starts again.

In the demo, only the people, the belt and the list of boxes follow a script. So there it's the humans who do as they are told.

## The robot

| | |
|---|---|
| Weight | 5.7 kg |
| Height | about 0.7 m with the arms raised halfway |
| Load | 1.5 kg |
| Drive | two DDSM115 motors, built into the wheels, 0.6 m/s |
| Steering | one STS3250 servo per wheel, 100° to each side |
| Arms | two STS3250 servos turn them, one ST3215 closes the pads |
| Cameras | three Orbbec Gemini 335 depth cameras: two in front, one behind |
| Lidar | one Livox Mid-360, a laser that measures distances all round |
| Other sensors | motion sensor (tilt and turning), distance sensor between the arms |
| Computers | Jetson Orin Nano for finding the way, ESP32 for balance |
| Battery | 6 cells, 24 V |

## System architecture

The software has two layers. The upper one decides where to drive and may take a tenth of a second to do so. The lower one keeps the robot upright and must answer every hundredth of a second. While driving, the upper layer sends down only a speed and a turning rate, so a slow route calculation can never make the robot fall.

```mermaid
flowchart TB
    subgraph upper [Finding the way: Jetson, ROS 2]
        EGO[ego.py<br/>own movement] --> MAP[RTAB-Map<br/>map, position on it]
        WAKE[wake.py<br/>place after switching on] --> MAP
        MAP --> NAV[Nav2<br/>route and speed<br/>10 times a second]
        STEPS[steps.py<br/>edges in the floor] --> NAV
    end
    subgraph lower [Balance: ESP32]
        BAL[control.py<br/>100 times a second] --> MOT[Wheel motors<br/>and arm servos]
    end
    NAV -- speed, turning rate --> BAL
```

| Program | Sensors it reads |
|---|---|
| `ego.py` | wheels, motion sensor, lidar |
| `wake.py` | lidar |
| RTAB-Map | front camera, lidar |
| `steps.py` | all three cameras |
| Nav2 | all three cameras, lidar |
| `control.py` | motion sensor, wheels, arm angle |

The upper layer runs on ROS 2, which passes messages between the programs. The diagram shows where each part will run on the real robot. Today both layers run on a PC against the simulator. `nav/sim_node.py` stands in for the hardware: it sends the same messages the real sensors would, with noise added.

## How it works

### Balance

The robot stands on two wheels, so it is always falling a little and has to drive under itself. `sim/control.py` calculates the wheel torque from four things:

| Input | Reason |
|---|---|
| tilt, compared with the tilt at which it would stand still | pushes back towards upright |
| how fast the tilt changes | stops it from swinging to and fro |
| speed, compared with the speed asked for | makes it drive |
| a slowly learned constant push | holds it on a ramp, and corrects a tilt sensor that is slightly wrong |

The tilt at which it stands still is not fixed. It moves when the arms swing or a box is lifted, because the centre of mass moves. The controller works it out from the arm angle and the load a hundred times a second, and leans before the weight can pull the robot over.

Alone, Zing turns by driving its wheels at different speeds. The steering servos are for driving as Mingle.

### Picking up a box

1. The front left depth camera measures where the box stands, relative to the edge of the table. Both are in the same picture, so an error in the camera's mounting affects both and cancels out.
2. The robot drives in with the pads open to 140 mm and closes them. Friction alone holds the box: 8 N per pad is enough for 1.5 kg, and the servo can give 17 N.
3. While lifting, the controller is told the growing weight, so that the lean changes with it.

When handing a box to a person, the arms become soft like a spring. The robot feels the person lift the box, holds on for another 5.5 seconds so that they can get a proper grip, and then lets go.

### Knowing where it is

Three programs share this job, because no single sensor is good enough:

- **`ego.py` measures its own movement.** Wheels and motion sensor say how far the robot went. That error grows with distance, so each lidar scan is matched with earlier scans taken nearby. A Kalman filter weighs both by how reliable they are.
- **RTAB-Map builds the map** and recognises places the robot has been to. While mapping, it may correct the position by 0.5 m at most. Without that limit, two aisles that look alike bent the whole map.
- **`wake.py` finds the start position.** After switching on, the robot turns round and compares the walls around it with the whole map. If two places fit equally well, it gives no answer and keeps looking. It also notices when someone has carried the robot elsewhere.

### Choosing the way

Nav2 plans the route on the map. For the driving itself it calculates 700 slightly different short drives ten times a second, each 2.5 seconds long. It scores them by distance to people and shelves and by progress along the route, and follows a blend of the best. That is how the robot gets round a person who stands on the route.

`steps.py` looks for edges in the floor. Zing can roll over a 2 cm edge, but at 0.5 m/s a 3 cm edge makes it fall. A height limit alone would not do, because a ramp is also higher than 3 cm. So the program compares neighbouring patches of floor: on a ramp the height changes a little from patch to patch, at an edge a lot. It remembers the edges it finds, but not those at the foot of something tall: that may be the other robot's wheels or somebody's shoes, and those move on.

### From drawing to simulation

One FreeCAD file builds Zing and Ming from a table of sizes. The same run checks for collisions through the full turn of the arms and writes the simulator's model, with weight and centre of mass of every part. The simulated robot therefore always matches the drawing.

## Measured in simulation

| Test | Result |
|---|---|
| Push of 80 N for 0.1 s | stays upright |
| Full turn of the arms with a 1.5 kg box | box moves 4 mm in the grip |
| Picking up and putting down a box | 20 of 20 |
| Handing a box to a person and taking it back | 15 of 15 |
| Mapping a building it had not seen, 93 m² | 89 m² mapped, no collision |
| Position error in that building | 6.5 cm typical, 19 cm at worst |

### Known limits

- The route planner gives up at some doors. The robot then stands still.
- Braking from 0.5 m/s takes 43 cm.
- Sitting down on the arm tips to rest fails more often than it works since the last design change.
- All results come from simulated buildings. No test on real hardware has been done.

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
