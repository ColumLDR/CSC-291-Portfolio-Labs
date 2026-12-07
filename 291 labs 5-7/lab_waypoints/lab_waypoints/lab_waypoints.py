"""Lab 5 — fly a path you design.  YOU EDIT THIS FILE.

The drone already knows how to fly to a point. Its firmware has a planner, and
the bridge exposes it: publish a position on `drone/goto` and the drone goes
there. You are not writing a controller.

What you are writing is the system around it. Which points, in what order? How
close is close enough to call it arrived? How long must it stay there before you
move on? Those decisions are the lab, and they are the same decisions you would
make on a real drone.

You write three small things and one interesting one:

    distance()        how far apart two points are
    should_advance()  when to move on to the next waypoint
    make_waypoints()  the path itself

`make_waypoints()` starts as two points you type by hand. Then you make it a
line. Then, in Part 7, you make it any shape you want. It is the same function
each time.

Two terminals:

    Terminal 2:  ros2 launch irm_drone_ros bridge.launch.py
    Terminal 3:  ros2 run lab_waypoints lab_waypoints

Look for the >>> TODO <<< blocks.
"""


from __future__ import annotations

import math
import numpy as np

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


class LabWaypointsNode(Node):
    def __init__(self):
        super().__init__("lab_waypoints")

        # >>> TODO 1 <<< Two numbers that decide when the drone has arrived.
        #
        # `tolerance` is how close, in meters, counts as being at a waypoint.
        # Too small and you never advance. Too large and you advance while the
        # drone is still a long way off.
        #
        # `hold_time` is how long, in seconds, it must stay that close before
        # you move on. Part 6 is an experiment about this number. Start at 0.0.
        self.tolerance = 0.12       # meters
        self.hold_time = 0.1        # seconds
        # <<<

        self.goto_pub = self.create_publisher(PoseStamped, "drone/goto", 10)
        self.create_subscription(Odometry, "drone/odom", self.on_odom, 10)

        self.waypoints = None
        self.index = 0
        self._in_tolerance_since = None
        self._t0 = None
        self._done = False

    # -- the part you write ----------------------------------------------------
    @staticmethod


    @staticmethod
    def distance(a, b) -> float:
        """The straight-line distance between two points in 3D.

        `a` and `b` are (x, y, z) tuples in meters.
        """
        # >>> DONE 2 <<< Return the distance.
        # Hint: Pythagoras, but with three terms. math.sqrt() is imported.
        distance = math.dist(a,b)
        return distance

    @staticmethod
    def should_advance(distance, tolerance, time_held, hold_time) -> bool:
        """True when it is time to move on to the next waypoint.

        `distance`  how far the drone is from the current waypoint (m)
        `time_held` how long it has been continuously within tolerance (s)
        """
        # >>> TODO 3 <<< Both conditions have to be satisfied.
        if(time_held >= hold_time and distance <= tolerance):
            return True
        else:
            return False

        

    @staticmethod
    def make_waypoints(wypts=((0.69, 0.3, 1.5), (-0.69, 0.3, 2.0), (-0.69, -0.3, 0.7), (0.69, -0.3, 0.10), (0.43, -0.3, 0.25), (-0.31, -0.15, 0.62), (-0.14, -0.15, 0.92), (0.64, 0.15, 0.57), (0.79, 0.15, 0.83), (-0.01, 0.15, 1.18), (-0.16, 0.15, 1.48), (0.88, 0.3, 1.09), (0.69, 0.3, 1.5)), n=8):
        # shapes
        # vertical letter A: (-0.8, 0.0, 0.2), (0.0, 0.0, 1.8), (0.8, 0.0, 0.2), (0.4, 0.0, 0.9), (-0.4, 0.0, 0.9)
        # E: (0.8, 0.0, 1.8), (-0.8, 0.0, 1.8), (-0.8, 0.0, 0.2), (0.8, 0.0, 0.2), (0.8, 0.0, 0.5), (-0.4, 0.0, 0.5), (-0.4, 0.0, 0.85), (0.5, 0.0, 0.85), (0.5, 0.0, 1.15), (-0.4, 0.0, 1.15), (-0.4, 0.0, 1.5), (0.8, 0.0, 1.5), (0.8, 0.0, 1.8)
        #E shift: (0.69, 0.3, 1.5), (-0.69, 0.3, 2.0), (-0.69, -0.3, 0.7), (0.69, -0.3, 0.1), (0.43, -0.3, 0.25), (-0.31, -0.15, 0.62), (-0.14, -0.15, 0.92), (0.64, 0.15, 0.57), (0.79, 0.15, 0.83), (-0.01, 0.15, 1.18), (-0.16, 0.15, 1.48), (0.88, 0.3, 1.09), (0.69, 0.3, 1.5)
        """The path the drone flies: a list of (x, y, z) points in meters.

        The drone flies a **straight line between consecutive points**, so the
        gaps between them are the resolution of whatever shape you are drawing.

        The rules, all of which the offline tests check before you ever fly:

          * at least two points
          * x and y within +/-1.5, z within 0.0 to 2.0 -- the geofence. The
            bridge REFUSES anything outside it.
          * nothing on the floor
          * no two points in a row the same
          * no single hop longer than 2 meters
          * the same list every time it is called

        You come back to this function three times:

          Part 4  two points you type by hand, just to fly something
          Part 5  a straight line of evenly spaced points, built with a loop
          Part 7  any shape you want

        Returns a list of (x, y, z) tuples.
        """
        # >>> TODO 4 <<< Build the list.
        # Start with two points. Fly it. Then come back and make it a line.

        def in_bounds(p):
            x, y, z = p
            return -1.5 <= x <= 1.5 and -1.5 <= y <= 1.5 and 0.1 <= z <= 2

        #find unit vector
        #find distance between points
        #divide distance by n
        #multiple unit vector by that division
        #find points by adding that multiplied vector to the starting point

        #distance between our points
        #put this inside a loop that covers each waypoint in the list
        # we are assuming we don't need to worry about going from zero to point 1
        finPts = []
        for j in range(len(wypts) - 1):
            P1 = np.array(wypts[j], dtype=float)
            P2 = np.array(wypts[j + 1], dtype=float)
            dist = LabWaypointsNode.distance(P1, P2)    
            if not in_bounds(P1):
                raise ValueError(f"Point {P1} is outside geofence bounds!")
            if not in_bounds(P2):
                raise ValueError(f"Point {P2} is outside geofence bounds!")
            if (dist >= 0.3):
                direc = P2 - P1
                vUnit = direc / dist
                mag = dist / n
                #vStep = (P2 - P1) / n
                vStep = vUnit * mag
                point_current = P1
                #loops and adds the step to each point, should make a line

                #finPts.append(tuple(P1))

                for i in range(n):
                    point_current = P1 + i * vStep
                    finPts.append(tuple(point_current))

                #finPts.append(tuple(P2))
            else:
                LabWaypointsNode.get_logger().info(f"Points P1, {P1} or P2, {P2} are out of tolerance")
        return finPts
        # <<<

    # -- provided --------------------------------------------------------------

    def send_current_waypoint(self):
        x, y, z = self.waypoints[self.index]
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)
        msg.pose.orientation.w = 1.0
        self.goto_pub.publish(msg)
        if self.index % 5 == 0 or len(self.waypoints) <= 10:
            self.get_logger().info(
                f"waypoint {self.index + 1}/{len(self.waypoints)} -> "
                f"({x:+.2f}, {y:+.2f}, {z:.2f})")

    def on_odom(self, msg):
        try:
            self._on_odom(msg)
        except NotImplementedError as exc:
            self._done = True
            self.get_logger().error(f"{exc} — write it, then run this again")

    def _on_odom(self, msg):
        if self._done:
            return

        p = msg.pose.pose.position
        current = (p.x, p.y, p.z)
        now = self.get_clock().now().nanoseconds * 1e-9

        if self.waypoints is None:
            for name in ("tolerance", "hold_time"):
                if getattr(self, name) is None:
                    self.get_logger().error(
                        f"{name} is still None — fill in TODO 1 in "
                        f"lab_waypoints.py, then rerun")
                    self._done = True
                    return

            plan = self.make_waypoints()
            # Fail with a sentence rather than a TypeError three lines later.
            # The geofence is deliberately NOT re-checked here: the bridge
            # already prints REFUSED for a bad point, and the offline tests
            # catch it before you fly at all.
            try:
                n = len(plan)
            except TypeError:
                n = 0
            if n < 2:
                self.get_logger().error(
                    "make_waypoints() did not return a list of at least two "
                    "points — run the offline tests, they say exactly what is "
                    "wrong")
                self._done = True
                return

            self.waypoints = plan
            self._t0 = now
            self.get_logger().info(f"flying {n} waypoints")
            self.send_current_waypoint()
            return

        d = self.distance(current, self.waypoints[self.index])

        if d <= self.tolerance:
            if self._in_tolerance_since is None:
                self._in_tolerance_since = now
            time_held = now - self._in_tolerance_since
        else:
            self._in_tolerance_since = None
            time_held = 0.0

        if not self.should_advance(d, self.tolerance, time_held, self.hold_time):
            return

        self.get_logger().info(
            f"  reached {self.index + 1}/{len(self.waypoints)} at "
            f"({current[0]:+.2f}, {current[1]:+.2f}, {current[2]:.2f}) "
            f"— {d:.3f} m off")
        self.index += 1
        self._in_tolerance_since = None

        if self.index < len(self.waypoints):
            self.send_current_waypoint()
        else:
            self._done = True
            self.get_logger().info(
                f"SEQUENCE COMPLETE — {len(self.waypoints)} waypoints in "
                f"{now - self._t0:.1f} s")


def main():
    rclpy.init()
    node = LabWaypointsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass          # Ctrl-C is the normal way to stop; not an error
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
