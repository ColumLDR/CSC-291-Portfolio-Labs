import rclpy
import numpy as np
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest, WorkspaceParameters, Constraints,
    PositionConstraint, OrientationConstraint, BoundingVolume,
    JointConstraint,
)
from shape_msgs.msg import SolidPrimitive
from control_msgs.action import GripperCommand, FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from math import acos, atan2, pi
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
from irm_tf import *



class MoveItBridge(Node):
    def __init__(self):
        super().__init__('moveit_bridge')

        self._action_client = ActionClient(self, MoveGroup, '/move_action')
        self._gripper_client = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        self._joint_client = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')

        self.subscription = self.create_subscription(
            TFSequence,
            '/ee_sequence',
            self.sequence_callback,
            10
        )

        self._pending_steps = []
        self._executing = False
        self._post_move_timer = None
        self._gripper_watchdog = None
        self._gripper_goal_handle = None
        self._gripper_active = False

        self.first_tf_lookup_done = False
        self.timer = self.create_timer(0.1, self.on_timer_tf)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.get_logger().info("Ready, listening on /ee_sequence")

    # -------------------------------------------------------------------------
    # Startup TF check
    # -------------------------------------------------------------------------

    def on_timer_tf(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'world', 'end_effector_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.05)
            )
            if not self.first_tf_lookup_done:
                T = mat_from_transform(t)
                self.get_logger().info('Current end-effector transform found successfully!')
                self.get_logger().info(f'Current end-effector transform:\n{T}')
                self.first_tf_lookup_done = True
            self.timer.cancel()
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().warn(f'Waiting for TF tree to populate: {e}', throttle_duration_sec=0.25)

    # -------------------------------------------------------------------------
    # Sequence entry point
    # -------------------------------------------------------------------------

    def sequence_callback(self, msg: TFSequence):
        if self._executing:
            self.get_logger().warn('A sequence is already running. Ignoring new sequence.')
            return

        if not msg.mats:
            self.get_logger().warn('Received an empty sequence, nothing to do.')
            return

        self.get_logger().info(f'Received sequence with {len(msg.mats)} step(s).')
        self._pending_steps = list(msg.mats)
        self._executing = True

        # Delay before first goal to let MoveGroup's execution threads from any
        # previous sequence fully exit.
        self._schedule_next_step(1.0)

    # -------------------------------------------------------------------------
    # Sequential step execution
    # -------------------------------------------------------------------------

    def _execute_next_step(self):
        if not self._executing:
            return
        if not self._pending_steps:
            self.go_to_home_configuration()
            self._executing = False
            self.get_logger().info('Sequence complete! Returning home.')
            return

        step = self._pending_steps.pop(0)
        label = step.desc if step.desc else '(unlabeled)'
        steps_left = len(self._pending_steps)
        self.get_logger().info(f'Executing step "{label}" ({steps_left} remaining after this)')

        # --- Special commands ---
        if step.desc == 'home':
            # Arm moves first via MoveGroup; gripper follows via its own action.
            close_step = TFMatrix()
            close_step.desc = 'close'
            self._pending_steps.insert(0, close_step)
            self.go_to_home_configuration()
            return
        if step.desc == 'open':
            self.send_gripper_command(1.5708)
            return
        if step.desc == 'close':
            self.send_gripper_command(0.0)
            return

        # --- Pose step: look up current EE transform and apply the delta ---
        T_current = self._get_current_ee_transform()
        if T_current is None:
            self.get_logger().error('TF lookup failed; aborting sequence.')
            self._abort_sequence()
            return

        T_delta = np.array(step.matrix).reshape(4, 4)
        T_target = T_current @ T_delta

        pose_stamped = pose_from_mat(T_target)
        pose_stamped.header.frame_id = 'world'
        pose_stamped.header.stamp = self.get_clock().now().to_msg()

        # Extract roll to detect joint5 rotation vs. Cartesian translation
        q = pose_stamped.pose.orientation
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = atan2(sinr_cosp, cosr_cosp)

        ROTATION_THRESHOLD_RAD = 0.035
        if abs(roll) > ROTATION_THRESHOLD_RAD:
            self.get_logger().info(f'Rotation detected (roll={roll:.4f} rad). Sending joint5 command.')
            roll_target = (roll + pi) % (2 * pi) - pi
            self.send_joint5_rotation(roll_target)
            return

        if not self._action_client.server_is_ready():
            self.get_logger().error('MoveGroup action server not ready; aborting sequence.')
            self._abort_sequence()
            return

        goal = MoveGroup.Goal()
        goal.request.group_name = 'arm'
        goal.request.num_planning_attempts = 10
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.1
        goal.request.max_acceleration_scaling_factor = 0.1
        goal.request.goal_constraints.append(self._make_pose_constraint(pose_stamped))

        self._action_client.send_goal_async(goal).add_done_callback(self._goal_response_callback)

    def _joint_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Joint trajectory goal rejected; aborting sequence.')
            self._abort_sequence()
            return
        self.get_logger().info('Joint trajectory accepted, executing...')
        goal_handle.get_result_async().add_done_callback(self._joint_result_callback)

    def _joint_result_callback(self, future):
        result = future.result().result
        if result.error_code == 0:
            self.get_logger().info('Joint trajectory completed successfully.')
        else:
            self.get_logger().warn(f'Joint trajectory finished with error code {result.error_code}; continuing.')
        self._schedule_next_step(0.3)

    def _abort_sequence(self):
        self._pending_steps.clear()
        self._executing = False
        self._gripper_active = False
        if self._post_move_timer is not None:
            self._post_move_timer.cancel()
            self._post_move_timer = None
        if self._gripper_watchdog is not None:
            self._gripper_watchdog.cancel()
            self._gripper_watchdog = None
        self._gripper_goal_handle = None

    # -------------------------------------------------------------------------
    # Action callbacks (chained to _execute_next_step on completion)
    # -------------------------------------------------------------------------

    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected by move_group; aborting sequence.')
            self._abort_sequence()
            return
        self.get_logger().info('Goal accepted, executing...')
        # Make a timer to enforce a minimum delay between steps, giving MoveGroup's execution manager time to reset.
        goal_handle.get_result_async().add_done_callback(self._result_callback)

    def _result_callback(self, future):
        result = future.result().result
        if result.error_code.val == 1:
            self.get_logger().info('Motion completed successfully.')
        else:
            self.get_logger().error(f'Motion failed (error code {result.error_code.val}); aborting sequence.')
            self._abort_sequence()
            return
        # Allow MoveGroup's execution manager to fully reset before the next goal.
        self._schedule_next_step(0.3)

    def _post_move_tick(self):
        if self._post_move_timer is not None:
            self._post_move_timer.cancel()
            self._post_move_timer = None
        self._execute_next_step()

    def _gripper_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Gripper goal rejected; aborting sequence.')
            self._abort_sequence()
            return
        self.get_logger().info('Gripper goal accepted, waiting for result...')
        self._gripper_goal_handle = goal_handle
        self._gripper_active = True
        goal_handle.get_result_async().add_done_callback(self._gripper_result_callback)
        self._gripper_watchdog = self.create_timer(5.0, self._gripper_watchdog_tick)

    def _gripper_watchdog_tick(self):
        self._gripper_watchdog.cancel()
        self._gripper_watchdog = None
        # Do NOT cancel the goal — keeps the gripper holding its position.
        # Only advance if we haven't already done so via the normal result path.
        if self._gripper_active:
            self._gripper_active = False
            self.get_logger().warn('Gripper action timed out (stalled?); continuing sequence.')
            self._execute_next_step()

    def _gripper_result_callback(self, future):
        if self._gripper_watchdog is not None:
            self._gripper_watchdog.cancel()
            self._gripper_watchdog = None
        self._gripper_goal_handle = None
        # Guard against a late result arriving after the watchdog already advanced.
        if self._gripper_active:
            self._gripper_active = False
            self.get_logger().info('Gripper movement complete.')
            self._execute_next_step()

    # -------------------------------------------------------------------------
    # Helpers
    # -------------------------------------------------------------------------

    def _schedule_next_step(self, delay_sec):
        if self._post_move_timer is not None:
            self._post_move_timer.cancel()
            self._post_move_timer = None
        self._post_move_timer = self.create_timer(delay_sec, self._post_move_tick)

    def _get_current_ee_transform(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'world', 'end_effector_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.5)
            )
            return mat_from_transform(t)
        except Exception as e:
            self.get_logger().error(f'TF lookup failed: {e}')
            return None

    def get_current_ee_orientation(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                'world', 'end_effector_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )
            return transform.transform.rotation
        except Exception as e:
            self.get_logger().warn(f'Could not get current EE orientation: {e}')
            return None

    def _make_pose_constraint(self, pose_stamped: PoseStamped):
        constraints = Constraints()
        self.get_logger().info(f'Target pose:\n{pose_stamped}')

        position = PositionConstraint()
        position.header = pose_stamped.header
        position.link_name = 'end_effector_link'
        position.target_point_offset.x = 0.0
        position.target_point_offset.y = 0.0
        position.target_point_offset.z = 0.0
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.SPHERE
        primitive.dimensions = [0.02]
        bv = BoundingVolume()
        bv.primitives.append(primitive)
        bv.primitive_poses.append(pose_stamped.pose)
        position.constraint_region = bv
        position.weight = 1.0
        constraints.position_constraints.append(position)
        return constraints

    def send_joint5_rotation(self, angle_rad):
        if not self._joint_client.server_is_ready():
            self.get_logger().error('Joint trajectory action server not ready; aborting sequence.')
            self._abort_sequence()
            return
        traj = JointTrajectory()
        traj.joint_names = ['joint5']
        point = JointTrajectoryPoint()
        point.positions = [angle_rad]
        point.time_from_start = Duration(sec=1, nanosec=0)
        traj.points.append(point)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self._joint_client.send_goal_async(goal).add_done_callback(
            self._joint_goal_response_callback
        )

    def send_gripper_command(self, target_gap: float):
        if not self._gripper_client.server_is_ready():
            self.get_logger().error('Gripper action server not ready; aborting sequence.')
            self._abort_sequence()
            return
        clamped_gap = max(0.0, min(target_gap, 1.5708))
        gripper_goal = GripperCommand.Goal()
        gripper_goal.command.position = clamped_gap
        gripper_goal.command.max_effort = 0.0
        self.get_logger().info(f'Sending gripper goal: {clamped_gap:.4f} rad')
        self._gripper_client.send_goal_async(gripper_goal).add_done_callback(
            self._gripper_response_callback
        )

    def go_to_home_configuration(self):
        if not self._action_client.server_is_ready():
            self.get_logger().error('MoveGroup action server not ready; aborting sequence.')
            self._abort_sequence()
            return
        self.get_logger().info("Sending robot to 'init' configuration...")
        goal = MoveGroup.Goal()
        goal.request.group_name = 'arm'
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.2
        goal.request.max_acceleration_scaling_factor = 0.2

        joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
        target_values = [0.0, 0.0, 0.0, 0.0, 0.0]
        constraints = Constraints()
        for name, val in zip(joint_names, target_values):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = val
            jc.tolerance_above = 0.001
            jc.tolerance_below = 0.001
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        goal.request.goal_constraints.append(constraints)

        self._action_client.send_goal_async(goal).add_done_callback(self._goal_response_callback)


# ---------------------------------------------------------------------------
# Utility: TF TransformStamped -> 4x4 numpy array
# ---------------------------------------------------------------------------

def mat_from_transform(t):
    x = t.transform.rotation.x
    y = t.transform.rotation.y
    z = t.transform.rotation.z
    w = t.transform.rotation.w
    tx = t.transform.translation.x
    ty = t.transform.translation.y
    tz = t.transform.translation.z
    return np.array([
        [1 - 2*(y**2 + z**2),     2*(x*y - z*w),     2*(x*z + y*w), tx],
        [    2*(x*y + z*w), 1 - 2*(x**2 + z**2),     2*(y*z - x*w), ty],
        [    2*(x*z - y*w),     2*(y*z + x*w), 1 - 2*(x**2 + y**2), tz],
        [              0.0,               0.0,               0.0,  1.0],
    ])


# ---------------------------------------------------------------------------
# Utility: 4x4 numpy array -> PoseStamped
# ---------------------------------------------------------------------------

def pose_from_mat(T):
    from math import asin, cos
    pose = PoseStamped()
    pose.pose.position.x = float(T[0, 3])
    pose.pose.position.y = float(T[1, 3])
    pose.pose.position.z = float(T[2, 3])

    if -1.01 <= T[2, 0] <= -0.99:
        rot_z = 0.0
        rot_y = pi / 2.0
        rot_x = rot_z + atan2(T[0, 1], T[0, 2])
    elif 0.99 <= T[2, 0] <= 1.01:
        rot_z = 0.0
        rot_y = -pi / 2.0
        rot_x = -rot_z + atan2(-T[0, 1], -T[0, 2])
    else:
        rot_y = -asin(T[2, 0])
        rot_x = atan2(T[2, 1] / cos(rot_y), T[2, 2] / cos(rot_y))
        rot_z = atan2(T[1, 0] / cos(rot_x), T[0, 0] / cos(rot_x))

    q = _quaternion_from_euler(rot_x, rot_y, rot_z)
    pose.pose.orientation.x = q[0]
    pose.pose.orientation.y = q[1]
    pose.pose.orientation.z = q[2]
    pose.pose.orientation.w = q[3]
    return pose


def _quaternion_from_euler(ai, aj, ak):
    from math import cos, sin
    ai /= 2.0; aj /= 2.0; ak /= 2.0
    ci = cos(ai); si = sin(ai)
    cj = cos(aj); sj = sin(aj)
    ck = cos(ak); sk = sin(ak)
    cc = ci * ck; cs = ci * sk; sc = si * ck; ss = si * sk
    q = np.empty((4,))
    q[0] = cj * sc - sj * cs
    q[1] = cj * ss + sj * cc
    q[2] = cj * cs - sj * sc
    q[3] = cj * cc + sj * ss
    return q


def main(args=None):
    rclpy.init(args=args)
    node = MoveItBridge()
    rclpy.spin(node)
    rclpy.shutdown()
