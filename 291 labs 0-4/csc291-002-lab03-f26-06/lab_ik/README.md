# lab_ik — Numerical Inverse Kinematics (Newton's Method)

Position IK for the ROBOTIS **OMX Follower** (`omx_f`, 5-DOF) by Newton's method.
The solver is a ROS node that publishes its solution to `joint_states` (so RViz
moves the arm); a driver sends the same solution to the real motors.

See the lab handout for the full instructions.

## Files

| File | Role |
|------|------|
| `lab_ik/nik.py` | The `NIK` node: `FK`, `get_j_inv`, and `newtons`. **You implement `newtons`.** |
| `lab_ik/examples.py` | FK reference values and seed demos (`ros2 run lab_ik examples`). |
| `lab_ik/ik_driver.py` | Solves with your `NIK`, then (optionally) drives the real arm. |
| `lab_ik/robot.py`, `lab_ik/dynamixel.py` | Direct motor control. |

You should only need to edit `nik.py`.

## Build

```bash
cd ~/ros_ws
colcon build --symlink-install --packages-select lab_ik
source install/setup.bash
```

## Check with the examples script

```bash
ros2 run lab_ik examples
```

The FK values it prints should match these:

| config | q = [j1 j2 j3 j4 j5] (rad) | FK position [x y z] (m) |
|--------|---------------------------|--------------------------|
| all zeros | [0, 0, 0, 0, 0] | [ 0.31288, −0.00160, 0.21065] |
| shoulder bent | [0, 0.6, 0, 0, 0] | [ 0.32016, −0.00160, 0.00787] |
| mixed A | [0.5, 0.3, −0.4, 0.2, 0.1] | [ 0.30043, 0.16846, 0.19730] |
| mixed B | [−0.7, 0.9, −1.2, 0.6, 0] | [ 0.28175, −0.24888, 0.14755] |

Once `newtons` works, the script also shows that the starting seed decides which
solution Newton's method finds and how fast it gets there, and saves a
convergence plot (`nik_convergence.png`).

## Run in RViz

```bash
# launch your omx_f description/RViz, then:
ros2 run lab_ik nik          # solves the target in nik.py:main and publishes it
```

Edit the target `Pose` in `nik.py`'s `main()` (defaults to x=0.20, y=0.0, z=0.15 m).

## Drive the real robot

```bash
ros2 run lab_ik ik_driver --xyz 0.20 0.00 0.15                          # dry run (default, safe)
ros2 run lab_ik ik_driver --xyz 0.20 0.00 0.15 --execute --duration 3   # moves hardware
```

`--duration` is how long the move takes in seconds; all joints start and finish
together. Before moving, the driver:

- keeps only solutions within the joint limits (`JOINT_LIMITS` in `robot.py`),
  re-running your solver from other seeds if needed;
- checks that the arm stays above the table at the goal and along the way
  (`--margin` adds extra clearance, in metres);
- asks you to press Enter.

If it refuses a move because the path would dip into the table, go to an
intermediate target first, e.g. `--xyz 0.31 0 0.21` (the all-zeros pose). Use
long durations while testing, and keep a hand near the power switch.
