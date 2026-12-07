"""
===========================================================
Your task is to implement two functions:

    cub_coef(qs, qg, T)      — compute cubic polynomial coefficients
    get_state_at_t(coefs, t) — evaluate position, velocity, acceleration

Everything else (ROS communication, IK, plotting, robot execution) is
provided.  Search for "TODO" to find all places you need to fill in.

Workflow
--------
1.  ros2 launch lab_tg ik_only.launch.py          # IK solver + joint states
2.  ros2 run   lab_tg lab_tg                       # this file

The node always shows the validation plot, but it only drives the robot
if the trajectory passes validation.
"""

# =============================================================================
#  PROVIDED — imports and configuration
# =============================================================================

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import MoveItErrorCodes

import time
import matplotlib.pyplot as plt
import numpy as np
from math import pi

from .poses import POSES
from .robot import *

PLANNING_GROUP  = "arm"
TIP_LINK        = "end_effector_link"
BASE_FRAME      = "world"
ARM_JOINTS      = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
ROBOT_PORT      = '/dev/ttyACM0'
ROBOT_BAUD      = 1_000_000
JOINT_SERVO_IDS = {'joint1': 11, 'joint2': 12, 'joint3': 13,
                   'joint4': 14, 'joint5': 15}
JOINT_VEL_LIMIT = 3.0  # rad/s — trajectories exceeding this get a warning

# How execute_trajectory_motors commands the servos. Same trajectory, three ways
# (compare their execution reports):
#   "profile_velocity" — goal position + planned v(t) as the servo's speed limit
#   "position_only"    — goal position only, speed limit 0 (which means no limit)
#   "segment_velocity" — goal position + the speed needed to get there in one step
EXEC_MODES  = ("profile_velocity", "position_only", "segment_velocity")
EXEC_MODE   = "profile_velocity"
SETTLE_TIME = 0.5  # s to wait after the last command before the final reading


# =============================================================================
#  PROVIDED — helper used inside cub_coef
#
#  delta_angle(a, b) returns the shortest signed difference (b - a)
#  normalised to [-π, π].  Use it instead of plain (qg - qs) so the
#  robot always takes the shortest path when an angle wraps past ±π.
# =============================================================================

def delta_angle(a: float, b: float) -> float:
    diff = b - a
    diff = (diff + pi) % (2.0 * pi) - pi
    return diff


# =============================================================================
#  TODO #1 — implement cub_coef
# =============================================================================

def cub_coef(qs: float, qg: float, T: float) -> list[float]:
    """
    Compute the coefficients of a cubic polynomial trajectory for a single joint.

    The polynomial must satisfy four boundary conditions:

        theta(0)     = qs      (start at qs)
        theta(T)     = qg      (end at qg)
        theta_dot(0) = 0       (start from rest)
        theta_dot(T) = 0       (end at rest)

    The cubic and its derivative are:

        theta(t)     = a0 + a1*t + a2*t^2 + a3*t^3
        theta_dot(t) = a1 + 2*a2*t + 3*a3*t^2

    Parameters
    ----------
    qs : float
        Start joint angle [rad].
    qg : float
        Goal joint angle [rad].
    T : float
        Total trajectory time [s].

    Returns
    -------
    list[float]
        Coefficients [a0, a1, a2, a3].

    Notes
    -----
    Use delta_angle(qs, qg) instead of (qg - qs) to handle angle
    wrap-around correctly.
    """
    # TODO: solve for a0, a1, a2, a3 and return them as a list [a0, a1, a2, a3]
    if T <= 0:
        raise ValueError("Total trajectory time T must be positive.")

    dq = delta_angle(qs, qg)

    a0 = qs
    a1 = 0.0
    a2 = (3.0 * dq) / (T ** 2)
    a3 = (-2.0 * dq) / (T ** 3)
    return [a0, a1, a2, a3]


# =============================================================================
#  TODO #2 — implement get_state_at_t
# =============================================================================

def get_state_at_t(coefs: list[float], t: float) -> dict[str, float]:
    """
    Evaluate the cubic trajectory at a given time.

    Parameters
    ----------
    coefs : list[float]
        Coefficients [a0, a1, a2, a3] from cub_coef.
    t : float
        Query time [s].

    Returns
    -------
    dict[str, float]
        Dictionary with keys:

        - ``"p"`` — position [rad]
        - ``"v"`` — velocity [rad/s]
        - ``"a"`` — acceleration [rad/s²]
    """
    # TODO: compute theta, theta_dot, theta_ddot from coefs and t, then return
    a0, a1, a2, a3 = coefs

    p = a0 + a1 * t + a2 * (t ** 2) + a3 * (t ** 3)
    v = a1 + 2.0 * a2 * t + 3.0 * a3 * (t ** 2)
    a = 2.0 * a2 + 6.0 * a3 * t

    return {
        "p": p,
        "v": v,
        "a": a,
    }
    #raise NotImplementedError("Implement get_state_at_t")


# =============================================================================
#  PROVIDED — helper to pack joint states into a ROS message
# =============================================================================

def convert_list_to_joint_state_msg(
    joint_names: list[str],
    joint_states: list[dict[str, float]],
) -> JointState:
    """
    Pack a list of per-joint state dicts into a JointState message.

    Parameters
    ----------
    joint_names : list[str]
        Ordered list of joint name strings.
    joint_states : list[dict[str, float]]
        One dict per joint, each with keys ``"p"`` (position),
        ``"v"`` (velocity), and ``"a"`` (acceleration).

    Returns
    -------
    JointState
        Message with position, velocity, and effort fields populated.
    """
    msg = JointState()
    msg.name     = joint_names
    msg.position = [j["p"] for j in joint_states]
    msg.velocity = [j["v"] for j in joint_states]
    msg.effort   = [j["a"] for j in joint_states]
    return msg


# =============================================================================
#  PROVIDED — ROS node (IK, joint state reading, RViz, robot execution)
# =============================================================================

class TrajGenFull(Node):

    def __init__(self) -> None:
        super().__init__('traj_gen_full')
        self.get_logger().info("Trajectory Generator Node has been initialized.")

        # One Robot for the whole run: every Robot() briefly disables torque on
        # all servos, which lets the arm sag. Opened before waiting on MoveIt
        # so an unplugged arm fails immediately. Servo order matches ARM_JOINTS.
        try:
            self.robot = Robot(
                port=ROBOT_PORT,
                mode=OperatingMode.POSITION,
                baudrate=ROBOT_BAUD,
                servo_ids=[JOINT_SERVO_IDS[name] for name in ARM_JOINTS],
                go_home_on_init=False,
                reboot_on_init=False,
            )
        except Exception as e:
            raise RuntimeError(
                f'Could not connect to the arm on {ROBOT_PORT} ({e}). '
                'Is the arm powered and plugged in?') from e

        self.cli =self.create_client(GetPositionIK, "/compute_ik")
        while not self.cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().info("Waiting for /compute_ik … is move_group up?")

        self.pub_joints = self.create_publisher(JointState, 'joint_states', 10)

    # ------------------------------------------------------------------
    def compute_ik(
        self,
        position: tuple[float, float, float],
        orientation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
        seed: dict[str, float] | None = None,
        avoid_collisions: bool = True,
        timeout: float = 0.05,
    ) -> dict[str, float] | None:
        """
        Call MoveIt's /compute_ik service.

        Parameters
        ----------
        position : tuple[float, float, float]
            Target (x, y, z) in metres, expressed in the world frame.
        orientation : tuple[float, float, float, float]
            Target orientation as (qx, qy, qz, qw) quaternion.
        seed : dict[str, float] or None
            Starting joint configuration ``{joint_name: angle}`` for the
            IK solver.  Pass the current joint positions so the solver
            stays close to the robot's present configuration and avoids
            unexpected elbow flips.
        avoid_collisions : bool
            Whether MoveIt should reject self-colliding solutions.
        timeout : float
            Solver time limit [s].

        Returns
        -------
        dict[str, float] or None
            Joint angles ``{joint_name: angle}`` on success, or ``None``
            if IK failed.
        """
        req = GetPositionIK.Request()
        req.ik_request.group_name       = PLANNING_GROUP
        req.ik_request.ik_link_name     = TIP_LINK
        req.ik_request.avoid_collisions = avoid_collisions
        req.ik_request.timeout          = Duration(seconds=timeout).to_msg()

        pose = PoseStamped()
        pose.header.frame_id = BASE_FRAME
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = position
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = orientation
        req.ik_request.pose_stamped = pose

        if seed is not None:
            js = JointState()
            js.name     = list(seed.keys())
            js.position = list(seed.values())
            req.ik_request.robot_state.joint_state = js

        future = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()

        if res is None:
            self.get_logger().error("IK service call failed (no response).")
            return None
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().warn(f"IK failed (code {res.error_code.val}).")
            return None

        sol = res.solution.joint_state
        return dict(zip(sol.name, sol.position))

    # ------------------------------------------------------------------
    def get_current_joints(self) -> dict[str, float] | None:
        """
        Read the current joint positions directly from the Dynamixel servos.

        /joint_states is not used: ik_only.launch.py publishes all-zero
        positions there, which is only correct if the arm is at home.

        Returns
        -------
        dict[str, float] or None
            ``{joint_name: angle_rad}`` for every arm joint, or ``None``
            if any servo did not respond.
        """
        by_id = self.robot.read_position_all(unit="rad")
        joints = {name: by_id.get(sid) for name, sid in JOINT_SERVO_IDS.items()}
        if any(v is None for v in joints.values()):
            return None
        return joints

    # ------------------------------------------------------------------
    def send_traj_to_rviz(self, traj_full: list[JointState], resolution: float) -> None:
        """
        Stream the trajectory to RViz at real-time speed for visualisation.

        Parameters
        ----------
        traj_full : list[JointState]
            Sequence of joint states, one per time step.
        resolution : float
            Time between consecutive states [s].
        """
        T     = len(traj_full) * resolution
        t_now = self.get_clock().now()
        t_end = t_now + rclpy.duration.Duration(
                    seconds=int(T), nanoseconds=int((T % 1) * 1e9))
        while self.get_clock().now() < t_end and rclpy.ok():
            idx = min(len(traj_full) - 1,
                      int(((self.get_clock().now() - t_now).nanoseconds / 1e9)
                          / resolution))
            traj_full[idx].header.stamp = self.get_clock().now().to_msg()
            self.pub_joints.publish(traj_full[idx])

    # ------------------------------------------------------------------
    def read_motor_state(self) -> tuple[list[float], list[float]]:
        """
        Read present positions [rad] and velocities [rad/s] from the servos.

        Returns
        -------
        tuple[list[float], list[float]]
            ``(positions, velocities)`` in ARM_JOINTS order, with ``nan`` for
            any servo that did not reply.
        """
        states = self.robot.read_state_all()
        nan = float('nan')
        pos = [states[sid][0] if states[sid][0] is not None else nan
               for sid in self.robot.servo_ids]
        vel = [states[sid][1] if states[sid][1] is not None else nan
               for sid in self.robot.servo_ids]
        return pos, vel

    # ------------------------------------------------------------------
    def execute_trajectory_motors(
        self,
        traj_full: list[JointState],
        joint_names: list[str],
        resolution: float,
        mode: str | None = None,
    ) -> dict:
        """
        Send the trajectory to the Dynamixel servos and record what they did.

        Step k is sent at start + k * resolution (not "sleep after each send",
        which drifts), then the servos' present position and velocity are read.

        Parameters
        ----------
        traj_full : list[JointState]
            Sequence of joint states to execute.
        joint_names : list[str]
            Names of the joints in the same order as traj_full positions.
        resolution : float
            Time between consecutive states [s].
        mode : str or None
            How to command the servos; one of EXEC_MODES. Defaults to EXEC_MODE.

        Returns
        -------
        dict
            Execution log for print_execution_summary() and plot_execution().
            Per-step entries hold one value per joint, in ARM_JOINTS order.
        """
        mode = mode or EXEC_MODE
        if mode not in EXEC_MODES:
            raise ValueError(f'Unknown mode {mode!r}; choose one of {EXEC_MODES}')

        # self.robot expects values in ARM_JOINTS order; raises if a joint is missing.
        order = [joint_names.index(name) for name in ARM_JOINTS]
        planned_p = [[js.position[i] for i in order] for js in traj_full]
        planned_v = [[js.velocity[i] for i in order] for js in traj_full]

        log = {
            'mode': mode, 'joint_names': list(ARM_JOINTS), 'resolution': resolution,
            'planned_p': planned_p, 'planned_v': planned_v,
            't_sched': [], 't_sent': [], 't_meas': [],
            'cmd_speed': [], 'cmd_ticks': [], 'cmd_vel_units': [],
            'meas_p': [], 'meas_v': [],
        }

        self.get_logger().info(f'Executing trajectory on motors ({mode}): {ARM_JOINTS}')
        t0 = time.monotonic()
        for k, (pos, vel) in enumerate(zip(planned_p, planned_v)):
            if mode == 'position_only':
                speed = [0.0] * len(pos)
            elif mode == 'segment_velocity':
                prev = planned_p[k - 1] if k > 0 else pos
                # At least one velocity unit, so the limit never rounds to 0
                speed = [max(abs(p - q) / resolution, VEL_UNIT_TO_RAD_PER_SEC)
                         for p, q in zip(pos, prev)]
            else:
                speed = [abs(v) for v in vel]

            t_sched = t0 + k * resolution
            time.sleep(max(0.0, t_sched - time.monotonic()))
            t_sent = time.monotonic()
            ticks, vel_units = self.robot.set_goal_position_all(pos, speed, verbose=False)
            meas_p, meas_v = self.read_motor_state()
            t_meas = time.monotonic()

            log['t_sched'].append(t_sched - t0)
            log['t_sent'].append(t_sent - t0)
            log['t_meas'].append(t_meas - t0)
            log['cmd_speed'].append(speed)
            log['cmd_ticks'].append(ticks)
            log['cmd_vel_units'].append(vel_units)
            log['meas_p'].append(meas_p)
            log['meas_v'].append(meas_v)

        # Let the servos finish, then see where they actually ended up
        time.sleep(SETTLE_TIME)
        log['final_p'], log['final_v'] = self.read_motor_state()
        log['t_final'] = time.monotonic() - t0
        return log

    # ------------------------------------------------------------------
    def destroy_node(self) -> None:
        """Disconnect from the servos, then destroy the node."""
        self.robot.dynamixel.disconnect()
        super().destroy_node()


# =============================================================================
#  PROVIDED — trajectory validation
# =============================================================================

def validate_trajectory(
    traj_full: list[JointState],
    joint_names: list[str],
    resolution: float,
    qs_current: dict[str, float],
    start_tol: float = 0.05,
    end_vel_tol: float = 1e-3,
) -> list[tuple[str, str]]:
    """
    Check a trajectory for common errors before execution.

    Parameters
    ----------
    traj_full : list[JointState]
        Sequence of joint states to validate.
    joint_names : list[str]
        Names of the joints in the same order as traj_full positions.
    resolution : float
        Time between consecutive states [s].
    qs_current : dict[str, float]
        Current joint positions ``{joint_name: angle_rad}``.
    start_tol : float
        Maximum allowed gap between the trajectory start and the current
        joint position before raising an error [rad].
    end_vel_tol : float
        Maximum allowed end velocity before raising an error [rad/s].

    Returns
    -------
    list[tuple[str, str]]
        List of ``(severity, message)`` pairs.  Severity is ``'error'``
        (blocks execution) or ``'warning'`` (asks for confirmation).
    """
    issues: list[tuple[str, str]] = []
    for j, name in enumerate(joint_names):
        if name in qs_current:
            diff = abs(traj_full[0].position[j] - qs_current[name])
            if diff > start_tol:
                issues.append(('error',
                    f"{name}: trajectory starts at {traj_full[0].position[j]:.3f} rad "
                    f"but robot is at {qs_current[name]:.3f} rad "
                    f"(gap = {diff:.3f} > tol = {start_tol})"))

        end_vel = abs(traj_full[-1].velocity[j])
        if end_vel > end_vel_tol:
            issues.append(('error',
                f"{name}: non-zero end velocity ({traj_full[-1].velocity[j]:.5f} rad/s)"))

        for i, js in enumerate(traj_full):
            if abs(js.velocity[j]) > JOINT_VEL_LIMIT:
                issues.append(('warning',
                    f"{name}: peak velocity {js.velocity[j]:.3f} rad/s at "
                    f"t = {i*resolution:.2f} s exceeds limit {JOINT_VEL_LIMIT:.1f} rad/s"))
                break
    return issues


# =============================================================================
#  PROVIDED — trajectory plot
# =============================================================================

def plot_trajectory(
    traj_full: list[JointState],
    joint_names: list[str],
    resolution: float,
    qs_current: dict[str, float] | None = None,
    issues: list[tuple[str, str]] | None = None,
) -> None:
    """
    Plot position and velocity profiles for every joint.

    Parameters
    ----------
    traj_full : list[JointState]
        Sequence of joint states to plot.
    joint_names : list[str]
        Names of the joints in the same order as traj_full positions.
    resolution : float
        Time between consecutive states [s].
    qs_current : dict[str, float] or None
        Current joint positions overlaid as a dashed green line.
    issues : list[tuple[str, str]] or None
        Output of validate_trajectory; displayed as annotations.
    """
    from matplotlib.gridspec import GridSpec
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch

    n     = len(joint_names)
    t_arr = np.array([i * resolution for i in range(len(traj_full))])

    fig = plt.figure(figsize=(max(4 * n, 8) + 3.5, 6))
    fig.suptitle('Trajectory Validation', fontsize=13)
    gs = GridSpec(2, n + 1, figure=fig,
                  width_ratios=[4] * n + [3.5], hspace=0.45, wspace=0.35)
    axes = [[fig.add_subplot(gs[r, c]) for c in range(n)] for r in range(2)]

    for j, name in enumerate(joint_names):
        pos = np.array([js.position[j] for js in traj_full])
        vel = np.array([js.velocity[j] for js in traj_full])

        ax = axes[0][j]
        ax.plot(t_arr, pos, 'b-', linewidth=2)
        ax.set_title(name, fontsize=10)
        ax.set_ylabel('Position (rad)')
        ax.set_xlabel('Time (s)')
        ax.grid(True, alpha=0.3)
        if qs_current and name in qs_current:
            ax.axhline(qs_current[name], color='green', linestyle='--', linewidth=1)
            diff = abs(pos[0] - qs_current[name])
            if diff > 0.05:
                ax.plot(t_arr[0], pos[0], 'rs', markersize=8, zorder=5,
                        label=f'gap={diff:.3f} rad')
                ax.legend(fontsize=7)

        ax = axes[1][j]
        ax.plot(t_arr, vel, 'b-', linewidth=2)
        ax.axhline(0, color='black', linewidth=0.5)
        ax.axhline( JOINT_VEL_LIMIT, color='orange', linestyle=':', linewidth=1)
        ax.axhline(-JOINT_VEL_LIMIT, color='orange', linestyle=':', linewidth=1)
        ax.fill_between(t_arr,  JOINT_VEL_LIMIT, vel,
                        where=(vel >  JOINT_VEL_LIMIT), color='orange', alpha=0.35)
        ax.fill_between(t_arr, -JOINT_VEL_LIMIT, vel,
                        where=(vel < -JOINT_VEL_LIMIT), color='orange', alpha=0.35)
        end_vel = vel[-1]
        if abs(end_vel) > 1e-3:
            ax.plot(t_arr[-1], end_vel, 'ro', markersize=8, zorder=5,
                    label=f'end={end_vel:.4f} rad/s')
            ax.legend(fontsize=7)
        ax.set_ylabel('Velocity (rad/s)')
        ax.set_xlabel('Time (s)')
        ax.grid(True, alpha=0.3)

    key_ax = fig.add_subplot(gs[:, n])
    key_ax.axis('off')
    key_ax.legend(handles=[
        Line2D([], [],  color='none',                    label='POSITION (top)'),
        Line2D([0],[0], color='blue',   lw=2,            label='Planned position'),
        Line2D([0],[0], color='green',  lw=1, ls='--',   label='Current position'),
        Line2D([0],[0], color='red',    marker='s', ms=7,
               ls='none',                                label='Start gap > 5 cm  ✗'),
        Line2D([], [],  color='none',                    label='VELOCITY (bottom)'),
        Line2D([0],[0], color='blue',   lw=2,            label='Planned velocity'),
        Line2D([0],[0], color='black',  lw=0.5,          label='Zero reference'),
        Line2D([0],[0], color='orange', lw=1, ls=':',
               label=f'±{JOINT_VEL_LIMIT} rad/s limit'),
        Patch(facecolor='orange', alpha=0.35,            label='Exceeds limit  ⚠'),
        Line2D([0],[0], color='red',    marker='o', ms=7,
               ls='none',                                label='Non-zero end vel  ✗'),
        Line2D([], [],  color='none',                    label='STATUS'),
        Line2D([], [],  color='none',                    label='✗  Error — blocks execution'),
        Line2D([], [],  color='none',                    label='⚠  Warning — asks confirm'),
    ], loc='upper left', fontsize=8, framealpha=0.9,
       handlelength=1.5, labelspacing=0.5, title='KEY', title_fontsize=9)

    if issues:
        lines = [('✗ ' if s == 'error' else '⚠ ') + m for s, m in issues]
        color = 'red' if any(s == 'error' for s, _ in issues) else 'darkorange'
        fig.text(0.5, -0.02, '\n'.join(lines), ha='center', fontsize=8,
                 color=color, bbox=dict(boxstyle='round', facecolor='mistyrose', alpha=0.8))

    plt.show()


# =============================================================================
#  PROVIDED — execution report (what the servos actually did)
# =============================================================================

def print_execution_summary(log: dict) -> None:
    """
    Print how closely the servos followed the planned trajectory.

    Parameters
    ----------
    log : dict
        Output of TrajGenFull.execute_trajectory_motors.
    """
    planned_p = np.array(log['planned_p'])
    meas_p    = np.array(log['meas_p'])
    t_sched   = np.array(log['t_sched'])
    t_meas    = np.array(log['t_meas'])
    speed     = np.array(log['cmd_speed'])
    units     = np.array(log['cmd_vel_units'])
    late_ms   = (np.array(log['t_sent']) - t_sched) * 1000

    print(f"\nExecution summary — EXEC_MODE = '{log['mode']}'")
    print(f"  Last command sent at {log['t_sent'][-1]:.3f} s "
          f"(planned {t_sched[-1]:.3f} s); worst step was "
          f"{late_ms.max():.1f} ms behind schedule")
    print(f"  {'joint':<8}{'max tracking err':>18}{'final err':>12}"
          f"{'sent as 0':>11}{'rounded to 0':>14}")
    for j, name in enumerate(log['joint_names']):
        # Compare against where the plan said to be at the moment of measurement
        plan_at_meas = np.interp(t_meas, t_sched, planned_p[:, j])
        track_err = np.nanmax(np.abs(meas_p[:, j] - plan_at_meas))
        final_err = log['final_p'][j] - planned_p[-1, j]
        sent_zero = int(np.sum(units[:, j] == 0))
        rounded   = int(np.sum((units[:, j] == 0) & (speed[:, j] > 0)))
        print(f"  {name:<8}{track_err:>14.4f} rad{final_err:>+8.4f} rad"
              f"{sent_zero:>8} / {len(units)}{rounded:>11}")
    print("  'sent as 0': steps whose speed limit was 0, which the servo treats as NO limit.")
    print("  'rounded to 0': of those, steps where a nonzero speed rounded down to 0 units "
          f"(< {VEL_UNIT_TO_RAD_PER_SEC / 2:.3f} rad/s).\n")


def plot_execution(log: dict) -> None:
    """
    Plot planned versus measured motion for every joint after execution.

    Rows: position, speed, and tracking error (measured minus planned).

    Parameters
    ----------
    log : dict
        Output of TrajGenFull.execute_trajectory_motors.
    """
    from matplotlib.gridspec import GridSpec
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch

    names     = log['joint_names']
    n         = len(names)
    t_sched   = np.array(log['t_sched'])
    t_sent    = np.array(log['t_sent'])
    t_meas    = np.array(log['t_meas'])
    planned_p = np.array(log['planned_p'])
    planned_v = np.array(log['planned_v'])
    meas_p    = np.array(log['meas_p'])
    meas_v    = np.array(log['meas_v'])
    units     = np.array(log['cmd_vel_units'])
    cmd_speed = units * VEL_UNIT_TO_RAD_PER_SEC   # what the servo was actually told
    tick_rad  = 2 * pi / 4096                     # servo encoder: 4096 ticks per revolution

    fig = plt.figure(figsize=(max(4 * n, 8) + 3.5, 9))
    fig.suptitle('Execution Report', fontsize=13)

    # Extra right column for the key panel
    gs = GridSpec(3, n + 1, figure=fig,
                  width_ratios=[4] * n + [3.5], hspace=0.45, wspace=0.5)
    axes = [[fig.add_subplot(gs[r, c]) for c in range(n)] for r in range(3)]

    for j, name in enumerate(names):
        plan_at_meas = np.interp(t_meas, t_sched, planned_p[:, j])

        ax = axes[0][j]
        ax.plot(t_sched, planned_p[:, j], 'b-', lw=2, label='Planned')
        ax.plot(t_meas, meas_p[:, j], '.-', color='darkorange', ms=3, lw=1,
                label='Measured')
        ax.plot(log['t_final'], log['final_p'][j], '*', color='green', ms=10,
                label=f"Settled ({log['t_final']:.2f} s)")
        ax.set_title(name, fontsize=10)
        ax.set_ylabel('Position (rad)')

        ax = axes[1][j]
        ax.plot(t_sched, np.abs(planned_v[:, j]), 'b-', lw=2, label='|Planned v|')
        ax.step(t_sent, cmd_speed[:, j], where='post', color='purple', lw=1.5,
                zorder=3, label='Speed limit sent')
        ax.plot(t_meas, np.abs(meas_v[:, j]), '.-', color='darkorange', ms=3, lw=1,
                label='|Measured v|')
        zero = units[:, j] == 0
        ax.plot(t_sent[zero], np.zeros(zero.sum()), 'rx', ms=6, alpha=0.4,
                label='Sent as 0 = NO limit')
        ax.set_ylabel('Speed (rad/s)')

        ax = axes[2][j]
        ax.axhline(0, color='black', lw=0.5)
        ax.plot(t_meas, meas_p[:, j] - plan_at_meas, '.-', color='crimson', ms=3,
                lw=1, label='Measured − planned')
        final_err = log['final_p'][j] - planned_p[-1, j]
        ax.plot(log['t_final'], final_err, '*', color='green', ms=10, label='Final error')
        final_ticks = round(final_err / tick_rad, 1) + 0.0   # + 0.0 turns -0.0 into 0.0
        ax.set_title(f'final error: {final_ticks:+.1f} ticks', fontsize=9)
        # Inside this band the error is smaller than the servo can measure
        ax.axhspan(-tick_rad, tick_rad, color='gray', alpha=0.2, lw=0)
        # Show at least ±5 ticks so sub-tick noise doesn't fill the whole plot
        lo, hi = ax.get_ylim()
        ax.set_ylim(min(lo, -5 * tick_rad), max(hi, 5 * tick_rad))
        ax.set_ylabel('Tracking error (rad)')

        for ax in (axes[0][j], axes[1][j], axes[2][j]):
            ax.set_xlabel('Time (s)')
            ax.grid(True, alpha=0.3)

    key_ax = fig.add_subplot(gs[:, n])
    key_ax.axis('off')
    key_ax.legend(handles=[
        Line2D([], [],  color='none',                     label='POSITION (top)'),
        Line2D([0],[0], color='blue',       lw=2,         label='Planned position'),
        Line2D([0],[0], color='darkorange', marker='.', lw=1,
               label='Measured position (servo)'),
        Line2D([0],[0], color='green',      marker='*', ms=10, ls='none',
               label=f"Settled, {SETTLE_TIME} s after last command"),
        Line2D([], [],  color='none',                     label='SPEED (middle)'),
        Line2D([0],[0], color='blue',       lw=2,         label='|Planned velocity|'),
        Line2D([0],[0], color='purple',     lw=1,         label='Speed limit sent to servo'),
        Line2D([0],[0], color='darkorange', marker='.', lw=1,
               label='|Measured velocity| (servo)'),
        Line2D([0],[0], color='red',        marker='x', ms=7, ls='none', alpha=0.6,
               label='Sent as 0: too small to send,\nservo reads it as NO limit'),
        Line2D([], [],  color='none',                     label='TRACKING ERROR (bottom)'),
        Line2D([0],[0], color='crimson',    marker='.', lw=1,
               label='Measured − planned'),
        Line2D([0],[0], color='green',      marker='*', ms=10, ls='none',
               label='Final error vs goal'),
        Patch(facecolor='gray', alpha=0.2,               label='±1 tick (servo resolution)'),
    ], loc='upper left', fontsize=8, framealpha=0.9,
       handlelength=1.5, labelspacing=0.5, title='KEY', title_fontsize=9)

    key_ax.text(0.02, 0.0,
                'UNITS\n'
                f'1 tick = 2π/4096 rad = {tick_rad:.6f} rad = {360 / 4096:.4f}°\n'
                f'1 speed unit = 0.229 rpm = {VEL_UNIT_TO_RAD_PER_SEC:.5f} rad/s',
                transform=key_ax.transAxes, fontsize=8, va='bottom', linespacing=1.6,
                bbox=dict(boxstyle='round', facecolor='white', alpha=0.9))

    plt.show()


# =============================================================================
#  main
# =============================================================================

def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    try:
        node = TrajGenFull()
    except RuntimeError as e:
        rclpy.logging.get_logger('traj_gen_full').error(str(e))
        rclpy.try_shutdown()
        return

    # finally disconnects from the servos on every exit path, including Ctrl-C.
    try:
        # -------------------------------------------------------------------
        # Goal pose — swap the key to try a different target.
        # Available poses: near_home, forward_mid, close_high,
        #                  extended_low, side_right, side_left, far_close
        # Check poses.py for more details.
        # -------------------------------------------------------------------
        p_goal, o_goal = POSES["side_left"]

        # PROVIDED: read where the robot currently is, straight from the servos
        qs = node.get_current_joints()
        if qs is None:
            node.get_logger().error(
                f'Could not read servo positions on {ROBOT_PORT}. '
                'Is the arm powered and plugged in?')
            return

        # PROVIDED: ask MoveIt for the joint angles that put the end-effector
        # at the goal pose, starting the search from the current configuration
        qg = node.compute_ik(p_goal, o_goal, seed=qs)
        if qg is None:
            node.get_logger().error(
                f'IK failed for {p_goal}. Try a different pose.')
            return

        print(f"Start joints : {qs}")
        print(f"Goal  joints : {qg}")

        T   = 3.0   # total time [s]
        res = 0.05  # time step  [s]

        joint_names = [n for n in ARM_JOINTS if n in qs and n in qg]

        # -------------------------------------------------------------------
        # TODO #3 — compute cubic coefficients for every joint.
        #
        # For each name in joint_names, call:
        #     cub_coef(qs[name], qg[name], T)
        # and collect the results in a list called coefs_all, one entry per
        # joint, in the same order as joint_names.
        #
        # Variables you already have:
        #     qs          — dict {joint_name: start angle [rad]} (from servos)
        #     qg          — dict {joint_name: goal angle [rad]}  (from IK)
        #     T           — total trajectory time [s]
        #     joint_names — list of joint names, in the order to use everywhere
        # -------------------------------------------------------------------
        coefs_all = []
        for name in joint_names:
            coefs_all.append(cub_coef(qs[name], qg[name], T)) 

        # -------------------------------------------------------------------
        # TODO #4 — sample the trajectory at each time step.
        #
        # Evaluate t = 0, res, 2*res, …, T  (include both endpoints).
        # At each t, call get_state_at_t for every joint's coefficients, then
        # pack the results into a JointState message with:
        #     convert_list_to_joint_state_msg(joint_names, states_at_t)
        # Append each message to traj_full.
        #
        # Variables you already have:
        #     T           — total trajectory time [s]
        #     res         — time step between samples [s]
        #     coefs_all   — list of [a0, a1, a2, a3], one per joint (TODO #3)
        #     joint_names — list of joint names, same order as coefs_all
        # -------------------------------------------------------------------
        traj_full = []  # replace this line
        num_steps = int(round(T / res))
        for i in range(num_steps+1):
            t = min(i * res, T)
            states_at_t = [get_state_at_t(coefs, t) for coefs in coefs_all]
            msg = convert_list_to_joint_state_msg(joint_names, states_at_t)
            traj_full.append(msg)


        # -------------------------------------------------------------------
        # PROVIDED: validate and plot — no changes needed below this line
        # -------------------------------------------------------------------
        issues = validate_trajectory(traj_full, joint_names, res, qs)
        plot_trajectory(traj_full, joint_names, res, qs_current=qs, issues=issues)

        errors   = [(s, m) for s, m in issues if s == 'error']
        warnings = [(s, m) for s, m in issues if s == 'warning']

        for _, m in warnings:
            node.get_logger().warn(m)
        for _, m in errors:
            node.get_logger().error(m)

        if errors:
            node.get_logger().error('Trajectory has errors — fix and re-run.')
            return

        if warnings:
            if input('Warnings present. Execute anyway? [y/N] ').strip().lower() != 'y':
                return

        node.send_traj_to_rviz(traj_full, res)
        log = node.execute_trajectory_motors(traj_full, joint_names, res)
        # print_execution_summary(log)  # optional text summary of tracking error
        plot_execution(log)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
