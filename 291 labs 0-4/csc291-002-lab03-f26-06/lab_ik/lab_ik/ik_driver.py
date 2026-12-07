#!/usr/bin/env python3
"""
ik_driver.py -- Solve position IK with the NIK node (nik.py), then optionally
drive the real OMX Follower to that configuration using the local robot.py /
dynamixel.py Robot class (direct Dynamixel control -- no MoveIt).

    # Dry run (DEFAULT, SAFE): solve + print the result. No motion.
    ros2 run lab_ik ik_driver --xyz 0.20 0.00 0.15

    # Actually move the hardware, taking 3 s for the move:
    ros2 run lab_ik ik_driver --xyz 0.20 0.00 0.15 --execute --duration 3

The IK solves in KINEMATIC (URDF) angles, where q=0 is the URDF zero pose
(upper arm straight up, forearm and wrist straight forward).  kin_to_motor()
converts those to MOTOR angles using the calibration below.  The servos use a
time-based profile, so the move speed is set by --duration (seconds), and all
joints start and finish together.  Robot.set_goal_position_all's JOINT_LIMITS
check is a hardware backstop only.  The table is handled here: every solution,
and the path from the arm's current pose to it, is checked with FK so that no
point on the arm's centreline goes below TABLE_Z + --margin.
"""

import argparse
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Pose

from .nik import NIK, OFFSETS, AXES, ROT, EE_OFFSET


# --- Kinematic (URDF) angle -> motor angle mapping (calibrated). ------------
#   motor_angle[j] = JOINT_SIGN[j] * kin_angle[j] + JOINT_OFFSET[j]
# JOINT_OFFSET: motor angles with the arm in the URDF zero pose (joints 1-4 sit
# at 2048 ticks = 0 rad; the wrist roll sits at 0 ticks = -pi).
# JOINT_SIGN: +1 where moving the joint in its URDF-positive direction (right-
# hand rule about its <axis>) increases the motor reading.
JOINT_SIGN = np.array([1.0, 1.0, 1.0, 1.0, 1.0])
JOINT_OFFSET = np.array([0.0, 0.0, 0.0, 0.0, -np.pi])
WRIST_ROLL_CLAMP = 3.1   # rad; keep joint5 off the 0/4095-tick edge

# --- Environment: the table is the plane z = TABLE_Z in the base frame. ------
TABLE_Z = 0.0            # m; the base sits directly on the table
SAMPLES_PER_LINK = 5     # points checked along each link, between joint frames
PATH_STEPS = 50          # configurations checked along a move

ARM_SERVO_IDS = [11, 12, 13, 14, 15]   # Dynamixel IDs for joint1..joint5
SERIAL_PORT = "/dev/ttyACM0"
ROBOT_BAUD = 1_000_000


def kin_to_motor(q_kin):
    """Convert kinematic (URDF) joint angles to motor angles."""
    m = JOINT_SIGN * np.asarray(q_kin, float) + JOINT_OFFSET
    # The wrist roll barely moves the tool tip (~1.6 mm off its axis), so clamping
    # it costs little.  Don't wrap it: position mode would spin the long way round.
    m[4] = np.clip(m[4], -WRIST_ROLL_CLAMP, WRIST_ROLL_CLAMP)
    return m


def motor_to_kin(m):
    """Inverse of kin_to_motor (ignoring the wrist-roll clamp)."""
    return (np.asarray(m, float) - JOINT_OFFSET) * JOINT_SIGN


def limit_violations(q_kin):
    """Joints whose motor angle breaks robot.JOINT_LIMITS, as [(id, angle, lo, hi)].
    Returns [] (with a warning) if robot.py can't be imported, e.g. no Dynamixel
    SDK on a dry-run machine."""
    try:
        from .robot import JOINT_LIMITS
    except ImportError:
        print("WARNING: could not import robot.JOINT_LIMITS; limits not checked.")
        return []
    return [(i, m, *JOINT_LIMITS[i]) for i, m in zip(ARM_SERVO_IDS, kin_to_motor(q_kin))
            if i in JOINT_LIMITS and not JOINT_LIMITS[i][0] <= m <= JOINT_LIMITS[i][1]]


def arm_points(q_kin):
    """Points along the arm's centreline (base frame): each joint frame origin
    from the shoulder (joint2) on, the tool tip, and SAMPLES_PER_LINK points
    along every link between them.  The base up to the shoulder never moves, so
    it is skipped.  Same transform chain as NIK.FK, keeping every frame."""
    R = np.eye(3)
    p = np.zeros(3)
    frames = []
    for i in range(5):
        p = p + R @ OFFSETS[i]
        frames.append(p.copy())
        R = R @ ROT[AXES[i]](q_kin[i])
    frames.append(p + R @ EE_OFFSET)
    frames = frames[1:]   # start at the shoulder (joint2)

    points = [frames[0]]
    for a, b in zip(frames[:-1], frames[1:]):
        for t in np.linspace(0, 1, SAMPLES_PER_LINK + 1)[1:]:
            points.append(a + t * (b - a))
    return np.array(points)


def table_clearance(q_kin):
    """Height (m) of the arm's lowest centreline point above the table."""
    return arm_points(q_kin)[:, 2].min() - TABLE_Z


def path_table_clearance(m_from, m_to):
    """Lowest table clearance along a move between two MOTOR configurations.
    Every joint gets the same move time and ramp, so the servos follow a
    straight line in joint space; sample it.  Returns (clearance, t_at_min)."""
    worst = (np.inf, 0.0)
    for t in np.linspace(0, 1, PATH_STEPS + 1):
        c = table_clearance(motor_to_kin(m_from + t * (m_to - m_from)))
        worst = min(worst, (c, t))
    return worst


def aimed_seed(pose):
    """Seed that points the base at the target.  Joints 2-5 all bend in one
    vertical plane, so the base angle comes straight from the target direction
    (measured from joint1's axis); the other joints start at 0.  For a target
    behind the base, face away from it and start with the shoulder leaning back,
    so joint1 stays within its limits."""
    seed = np.zeros(5)
    yaw = np.arctan2(pose.position.y, pose.position.x - OFFSETS[0][0])
    if abs(yaw) > np.pi / 2:
        yaw -= np.sign(yaw) * np.pi
        seed[1] = -1.0
    seed[0] = yaw
    return seed


def solve_within_limits(pose, margin=0.0, tries=20):
    """Solve IK, seeding first with the base aimed at the target (aimed_seed),
    then from random poses inside the joint limits, until a solution respects
    the joint limits AND
    keeps the arm at least `margin` above the table.  The arm is redundant for
    position, so different seeds give different (all valid) solutions -- some
    reach the target from behind, fold the elbow back, or dip a link into the
    table, which these checks reject.  Returns (q, FK(q)) or (None, None)."""
    try:
        from .robot import JOINT_LIMITS
        lo, hi = np.array([JOINT_LIMITS[i] for i in ARM_SERVO_IDS]).T
    except ImportError:
        lo, hi = np.full(5, -np.pi), np.full(5, np.pi)
    rng = np.random.default_rng()
    for attempt in range(tries):
        if attempt == 0:
            seed = aimed_seed(pose)
        else:
            seed = motor_to_kin(rng.uniform(lo, hi))
            seed[4] = 0.0   # wrist roll barely matters; keep it centred
        node = NIK(pose_desired=pose, q_seed=seed)
        q = node.sol
        p_fk = node.FK(q) if q is not None else None
        node.destroy_node()
        if q is None:
            continue
        bad = limit_violations(q)
        if bad:
            print(f"Attempt {attempt + 1}: solution breaks joint limits "
                  + ", ".join(f"id {i} -> {m:.3f} ({l}..{h})" for i, m, l, h in bad)
                  + "; retrying with a new seed.")
            continue
        clearance = table_clearance(q)
        if clearance < margin:
            print(f"Attempt {attempt + 1}: arm dips to {clearance * 1000:.0f} mm from "
                  f"the table (need {margin * 1000:.0f} mm); retrying with a new seed.")
            continue
        if attempt > 0:
            print(f"Found a usable solution on attempt {attempt + 1}.")
        return q, p_fk
    return None, None


def drive_robot(q_kin, duration=3.0, margin=0.0):
    """Check the path from the arm's current pose against the table, then send
    the solved configuration to the real arm.  Imported lazily so the dry-run
    path never needs the Dynamixel SDK / hardware."""
    from .robot import Robot
    from .dynamixel import OperatingMode

    motor_angles = kin_to_motor(q_kin)
    print("Connecting to robot ...")
    robot = Robot(port=SERIAL_PORT, baudrate=ROBOT_BAUD, mode=OperatingMode.POSITION,
                  servo_ids=ARM_SERVO_IDS, go_home_on_init=False, reboot_on_init=False)
    try:
        current = robot.read_position_all()
        if any(current[i] is None for i in ARM_SERVO_IDS):
            print("Could not read every joint's current position; not moving.")
            return
        m_from = np.array([current[i] for i in ARM_SERVO_IDS])
        clearance, t = path_table_clearance(m_from, motor_angles)
        if clearance < margin:
            print(f"The move would bring the arm to {clearance * 1000:.0f} mm from the "
                  f"table ({t:.0%} of the way there; need {margin * 1000:.0f} mm). Not "
                  "moving. Try going to an intermediate target first, e.g. "
                  "--xyz 0.31 0 0.21 (the q=0 pose).")
            return
        print(f"Path clears the table by at least {clearance * 1000:.0f} mm.")
        input(f"About to move the robot over {duration:.1f} s. Press Enter to move "
              "(Ctrl+C to cancel)...")
        robot.set_goal_position_all(list(motor_angles), move_time=duration)
    finally:
        robot.dynamixel.disconnect()
    print("Done.")


def main(args=None):
    p = argparse.ArgumentParser(description="Newton's-method position IK + drive.")
    p.add_argument("--xyz", nargs=3, type=float, required=True, metavar=("X", "Y", "Z"),
                   help="target tool-tip position in metres (base frame)")
    p.add_argument("--execute", action="store_true",
                   help="ACTUALLY MOVE THE HARDWARE (default is a safe dry run)")
    p.add_argument("--duration", type=float, default=3.0,
                   help="seconds the move takes (all joints finish together)")
    p.add_argument("--margin", type=float, default=0.0,
                   help="minimum clearance (m) between the arm's centreline and the table")
    args = p.parse_args(sys.argv[1:] if args is None else args)

    # Solve using the NIK node from the lab, keeping only solutions the arm can
    # actually reach within its joint limits.
    rclpy.init()
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = args.xyz
    q, p_fk = solve_within_limits(pose, margin=args.margin)
    rclpy.shutdown()

    print("=" * 56)
    print(f"target position (m):   {np.round(args.xyz, 5)}")
    if q is None:
        print("solver: NO SOLUTION FOUND within the joint limits and above the table")
        print("=" * 56)
        return
    print(f"q_solution (rad):      {np.round(q, 5)}")
    print(f"fk(q_solution) (m):    {np.round(p_fk, 5)}")
    print(f"motor angles (rad):    {np.round(kin_to_motor(q), 5)}")
    print(f"table clearance (m):   {table_clearance(q):.4f}")
    print("=" * 56)

    if not args.execute:
        print("Dry run only. Re-run with --execute to move the hardware.")
        return

    drive_robot(q, duration=args.duration, margin=args.margin)


if __name__ == "__main__":
    main()
