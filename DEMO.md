# Demo day: Search the warehouse

## Before the slot (at home, the day before)

```bash
cd ~/group/cse180-warehouse-searchj
source /opt/ros/jazzy/setup.bash && source ~/MRTP/MRTP/install/setup.bash
colcon build
```

Check that `yolov8n.pt` is in this folder (the detector loads it from the folder it is started in).

Upload a zip of the workspace to Canvas with `requirements.txt` (what we installed with pip).

## In the lab, 10 minutes early

Put `demo_world.sdf` (given at the start of the session) in this folder.

Every terminal starts with:

```bash
export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA   # draw on the NVIDIA GPU (WSL)
source /opt/ros/jazzy/setup.bash && source ~/MRTP/MRTP/install/setup.bash
cd ~/group/cse180-warehouse-searchj && source install/setup.bash
```

**Terminal 1: the warehouse and Nav2.** Wait until `Managed nodes are active` is printed twice.

```bash
ros2 launch gazeboenvs tb4_warehouse.launch.py world:=$PWD/demo_world.sdf \
    use_composition:=False use_rviz:=False
```

- `demo_world.sdf` is the file the TA gives out on demo day; save it in the repo root first. Until then use `world:=$PWD/pilot_world.sdf`. If the file doesn't exist, Gazebo loads no world, the robot is never spawned, and Nav2 repeats `Invalid frame ID "odom"` forever.
- `use_composition:=False` avoids a Nav2 start-up hang we hit on this laptop.
- On a slow laptop add `headless:=True` to close the Gazebo window (the simulation still runs).

**Terminal 2: RViz, to show the run live.**

```bash
rviz2 -d search/rviz/search.rviz --ros-args -p use_sim_time:=true
```

**Terminal 3: the search.** Starts the detector and the search node.

```bash
ros2 launch search search.launch.py
```

The run takes about 12 to 15 minutes. At the end the robot returns to its start pose and prints:

```
================ PEOPLE FOUND ================
  id        x [m]      y [m]   detections
  P1        -5.33     -12.01           38
  ...
```

## What to show the TA while it runs

| In RViz | What it shows |
|---|---|
| Map + robot model | AMCL localization in `map` |
| Green line | Nav2 plan to the next waypoint |
| Detections panel | Camera image with YOLO's boxes and scores |
| Small orange dots | Every detection projected to `map` (the geometry) |
| Grey spheres | Candidates seen fewer than 5 times (not reported yet) |
| Green cylinders with labels | Confirmed people: position and detection count |

Good moments to point at:

- **During a spin**, the person's box slides across the camera image but the orange dots stay in one spot. That is the transform looked up at the image timestamp.
- **Terminal 3** prints one line per projected detection: `person: px=(u,v) wxh -> map=(x,y)`.

## Demo questions

**Why is the optical frame oriented the way it is?**
The pinhole model works in image coordinates: u grows to the right and v grows down, and the
camera looks along its optical axis. The optical frame matches that: z forward out of the lens,
x right, y down. So X = (u − cx)·d/fx, Y = (v − cy)·d/fy, Z = d works directly. The robot frame
(x forward, z up) is the ROS body convention, so TF2 rotates between them.

**Why the transform at the image's timestamp?**
A detection describes where the robot was when the image was taken. The detector answers later,
and in the sim the depth image arrives ~0.6 s after the color image. At 1 rad/s of spin, 0.6 s is
34°: at 5 m that puts the person ~3 m sideways. We match the depth image by the same stamp
(waiting for it if needed) and look up map ← camera at that stamp.

**What does the merge rule do with two people closer than 0.6 m?**
A new detection within M = 0.6 m of a known person is averaged into it. Two people closer than
0.6 m become one estimate between them, with the detections of both. People seen fewer than 5
times are not reported (a chair was seen 3 times in testing).

**Robustness checks in the geometry**

- Median depth of the central 50% of the box, ignoring no-return pixels (NaN/inf), and at least
  20% valid pixels.
- A box wider than 0.8 m at its depth is rejected: right next to a person, YOLO's box is huge and
  its central pixels see past the person (found in the practice world: a 113 px box at 2.07 m).
- Height of the point in `map` must be 0.1 to 2.2 m.

## If something goes wrong

| Symptom | Fix |
|---|---|
| Nav2 never prints `Managed nodes are active` | Ctrl+C terminal 1 and start it again with `use_composition:=False` |
| Laptop very slow | `headless:=True` in terminal 1, close other apps |
| `no camera_info yet` / no depth | Simulation not running or still starting |
| Tour prints `retry` | Nav2 is restarting itself; the tour waits and continues |
