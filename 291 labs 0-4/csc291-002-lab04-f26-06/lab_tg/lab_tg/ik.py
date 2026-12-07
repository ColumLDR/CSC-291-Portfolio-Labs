#!/usr/bin/env python3
"""
ik_solver.py -- Scaffolding for querying MoveIt 2's IK solver via /compute_ik.

Turns a Cartesian pose into a joint configuration for the ROBOTIS OMX
Follower arm. Students call compute_ik() to convert their Cartesian waypoints
into joint-space targets, then build the trajectory themselves (interpolation,
timing, velocity profiles).

Prerequisite: move_group must be running (your headless MoveIt launch), since
it is the node that advertises the /compute_ik service.

Run with:  ros2 run <your_pkg> ik_solver
       or:  python3 ik_solver.py
"""

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import MoveItErrorCodes
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState


# --- Adjust these to match your MoveIt config / SRDF -----------------------
PLANNING_GROUP = "arm"                 # <group name="..."> in your SRDF
TIP_LINK       = "end_effector_link"   # IK/tip link for that group
BASE_FRAME     = "world"           # frame the target pose is given in
# ---------------------------------------------------------------------------


class IKSolver(Node):
    def __init__(self):
        super().__init__("ik_solver")
        self.cli = self.create_client(GetPositionIK, "/compute_ik")
        while not self.cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().info("Waiting for /compute_ik ... is move_group up?")

    def compute_ik(self, position, orientation=(0.0, 0.0, 0.0, 1.0),
                   seed=None, avoid_collisions=True, timeout=0.05):
        """
        position:    (x, y, z) in metres, expressed in BASE_FRAME
        orientation: (x, y, z, w) quaternion  (see 5-DOF note below)
        seed:        optional dict {joint_name: angle} to seed the solver.
                     Pass the PREVIOUS waypoint's solution here so consecutive
                     configurations stay close -- this is what keeps your
                     joint-space trajectory continuous and avoids elbow flips.
        returns:     dict {joint_name: angle} on success, else None
        """
        req = GetPositionIK.Request()
        req.ik_request.group_name = PLANNING_GROUP
        req.ik_request.ik_link_name = TIP_LINK
        req.ik_request.avoid_collisions = avoid_collisions
        req.ik_request.timeout = Duration(seconds=timeout).to_msg()

        pose = PoseStamped()
        pose.header.frame_id = BASE_FRAME
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = position
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = orientation
        req.ik_request.pose_stamped = pose

        if seed is not None:
            js = JointState()
            js.name = list(seed.keys())
            js.position = list(seed.values())
            req.ik_request.robot_state.joint_state = js

        future = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()

        if res is None:
            self.get_logger().error("Service call failed (no response).")
            return None

        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().warn(
                f"IK failed (MoveItErrorCodes.val = {res.error_code.val}).")
            return None

        sol = res.solution.joint_state
        return dict(zip(sol.name, sol.position))


def main():
    rclpy.init()
    node = IKSolver()

    # Single-pose smoke test.
    result = node.compute_ik(position=(0.15, 0.0, 0.15))
    node.get_logger().info(f"Solution: {result}")

    # Sketch of how students would use it across waypoints, seeding each
    # solve with the previous solution for a smooth joint-space path:
    #
    #   waypoints = [(0.15, 0.0, 0.20), (0.15, 0.05, 0.18), ...]
    #   seed, joint_path = None, []
    #   for wp in waypoints:
    #       q = node.compute_ik(position=wp, seed=seed)
    #       if q is None:
    #           break            # handle unreachable waypoint
    #       joint_path.append(q)
    #       seed = q
    #   # ... then interpolate / time-parameterize joint_path ...

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()