"""Lab 6 — cubic polynomial trajectories in 3D.  YOU EDIT THIS FILE.

You have done this before, on the arm: given a start angle, a goal angle and a
duration, you solved for the four coefficients of a cubic that starts at rest
and ends at rest, then sampled it at fixed time steps.

Here it is the same maths in **three Cartesian axes** instead of N joints. One
cubic for x, one for y, one for z, all sharing the same duration T.

The difference from Lab 5 is worth naming. There you sampled a curve by *index*
— point 3 of 12 — which describes a shape and nothing else. Here the parameter
is **time**, so the trajectory has a speed at every instant, and "start and end
at rest" is a real condition you can check rather than a decoration.

Two terminals. `goto_duration` must equal your sampling step: the drone flies
each leg in exactly that many seconds, so matching them is what keeps your
schedule.

    Terminal 2:  ros2 launch irm_drone_ros bridge.launch.py goto_duration:=0.5
    Terminal 3:  ros2 run lab_traj lab_traj

Look for the >>> TODO <<< blocks.
"""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


class LabTrajNode(Node):
    def __init__(self):
        super().__init__("lab_traj")

        # >>> TODO 1 <<< Where the trajectory starts and ends, (x, y, z) in
        # meters. Both inside the geofence: x, y in [-1.5, 1.5], z in [0.0, 2.0].
        # Make it a decent distance -- a short hop will not show you much.

        # Declare parameters with default values
        self.declare_parameter('C_OR_Q', 'cubic')
        self.declare_parameter('set_duration', 6)

        # Retrieve parameter values
        str_val = self.get_parameter('C_OR_Q').value
        int_val = self.get_parameter('set_duration').value
        self.get_logger().info(f'Got: {str_val}, {int_val}')




        self.start = (-1,0.6,0.2)
        self.goal = (1.3,1.2,0.9)
        # <<<

        # >>> TODO 2 <<< How long the whole move should take, and how often to
        # sample it.
        #
        # `step` must match the bridge's goto_duration, because the drone flies
        # every leg in exactly that many seconds. Match them and the flight
        # takes `duration` seconds and reproduces your speed profile; get them
        # out of step and the timing you designed is thrown away.
        self.duration = self.get_parameter('set_duration').value         # T, seconds
        self.step = 0.5                                                  # sampling interval, seconds
        # <<<

        # No tolerance, no hold. A trajectory has a *schedule*: sample i is
        # due at time i * step, and that is when it gets sent, whether or not
        # the drone has caught up. Lab 5 waited for arrival because a list
        # of waypoints has no timing to keep. This one does.

        self.goto_pub = self.create_publisher(PoseStamped, "drone/goto", 10)
        self.create_subscription(Odometry, "drone/odom", self.on_odom, 10)

        self.waypoints = None
        self.index = 0
        self._t0 = None            # when the schedule started (None until then)
        self._max_lag = 0.0
        self._done = False

    # -- the part you write ----------------------------------------------------

    @staticmethod
    def cubic_coefficients(p0, pf, T, setting="cubic"):
        """Coefficients [a0, a1, a2, a3] of a cubic for ONE axis.

        The cubic and its derivative are

            p(t)  = a0 + a1*t + a2*t^2 + a3*t^3
            p'(t) =      a1 + 2*a2*t + 3*a3*t^2

        and must satisfy four conditions — the same four as on the arm:

            p(0) = p0        start at the start
            p(T) = pf        end at the goal
            p'(0) = 0        start at rest
            p'(T) = 0        end at rest

        Solve those for a0..a3. Two of them fall straight out of the t = 0
        conditions; the other two need a little algebra.

        Returns a list of four floats.
        """
        # >>> TODO 3 <<< Solve for the four coefficients.
        #setting = self.get_parameter('C_OR_Q').value
        # P0 = a0
        # p'(0) = a1
        # 
        #print(f"Calculating {setting} coefficients from {p0} to {pf}", flush=True)
        if T <= 0:
                raise ValueError("Duration T must be positive.")
        if setting == "quintic":  #does a quintic instead
            #print(f"Entered {setting}", flush=True)
            dp = pf - p0
            a0 = float(p0)
            a1 = 0.0
            a2 = 0.0
            a3 = 10.0 * dp / (T ** 3)
            a4 = -15.0 * dp / (T ** 4)
            a5 = 6.0 * dp / (T ** 5)
            return [a0, a1, a2, a3, a4, a5]
        else:
            dp = pf - p0
            a0 = p0
            a1 = 0.0
            a2 = 3.0 * dp / (T ** 2)
            a3 = -2.0 * dp / (T ** 3)
            return [a0, a1, a2, a3]
        
        return [a0, a1, a2, a3]

        # <<<

    @staticmethod
    def position_at(coefs, t):
        """Evaluate the cubic at time `t`. `coefs` is [a0, a1, a2, a3]."""
        # >>> TODO 4 <<< Evaluate the polynomial.
        #raise NotImplementedError("TODO 4: implement position_at()")
        if len(coefs) > 4: #includes extra values if they exist
            a0, a1, a2, a3, a4, a5 = coefs
            return (
                a0
                + a1 * t
                + a2 * (t ** 2)
                + a3 * (t ** 3)
                + a4 * (t ** 4)
                + a5 * (t ** 5)
            )
        else:    
            a0, a1, a2, a3 = coefs
            return a0 + a1 * t + a2 * (t ** 2) + a3 * (t ** 3)
        # <<<

    @staticmethod
    def velocity_at(coefs, t):
        """Evaluate the cubic's first derivative at time `t`.

        This is what makes "starts and ends at rest" checkable rather than
        decorative — your node reports it at both ends when it finishes.
        """
        # >>> TODO 5 <<< Differentiate the polynomial and evaluate it.
        #raise NotImplementedError("TODO 5: implement velocity_at()")
        if len(coefs) > 4: #includes extra values if they exist
            a0, a1, a2, a3, a4, a5 = coefs
            return (
                a1
                + 2.0 * a2 * t
                + 3.0 * a3 * (t ** 2)
                + 4.0 * a4 * (t ** 3)
                + 5.0 * a5 * (t ** 4)
            )
        else:
            a0, a1, a2, a3 = coefs
            return a1 + 2.0 * a2 * t + 3.0 * a3 * (t ** 2)
        # <<<

    # -- provided --------------------------------------------------------------

    @staticmethod
    def distance(a, b) -> float:
        return math.sqrt((a[0] - b[0]) ** 2
                         + (a[1] - b[1]) ** 2
                         + (a[2] - b[2]) ** 2)

    @classmethod
    def sample_times(cls, duration, step):
        """0, step, 2*step, … duration — both endpoints included."""
        n = int(round(duration / step))
        return [min(i * step, duration) for i in range(n + 1)]

    @classmethod
    def build_trajectory(cls, start, goal, duration, step, setting="cubic"): #changed
        """The whole trajectory: one cubic per axis, sampled in time.

        Returns (waypoints, speeds) — a list of (x, y, z) and the speed at each
        of those instants, both in sample order.
        """
        coefs = [cls.cubic_coefficients(start[i], goal[i], duration, setting)
                 for i in range(3)]
        waypoints, speeds = [], []
        for t in cls.sample_times(duration, step):
            waypoints.append(tuple(cls.position_at(coefs[i], t)
                                   for i in range(3)))
            v = [cls.velocity_at(coefs[i], t) for i in range(3)]
            speeds.append(math.sqrt(sum(c * c for c in v)))
        return waypoints, speeds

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

    def on_odom(self, msg):
        try:
            self._on_odom(msg)
        except NotImplementedError as exc:
            self._done = True
            self.get_logger().error(f"{exc} — write it, then run this again")

    def _on_odom(self, msg):
        if self._done:
            return

        if self.waypoints is None:
            for name in ("start", "goal", "duration", "step"):
                if getattr(self, name) is None:
                    self.get_logger().error(
                        f"{name} is still None — fill in the TODOs in "
                        f"lab_traj.py, then rerun")
                    self._done = True
                    return
            self.waypoints, self.speeds = self.build_trajectory(
                self.start, self.goal, self.duration, self.step, self.get_parameter('C_OR_Q').value) #changed
            self.get_logger().info(
                f"trajectory: {len(self.waypoints)} samples over "
                f"{self.duration:.1f} s")
            self.get_logger().info(
                f"  speed at start {self.speeds[0]:.3f} m/s, "
                f"at end {self.speeds[-1]:.3f} m/s, "
                f"peak {max(self.speeds):.3f} m/s")
            # Fly to the beginning first. The clock does not start until the
            # drone is actually there -- otherwise the "lag" below would just
            # be measuring the distance from home to the start of the curve.
            self.get_logger().info("moving to the start of the trajectory ...")
            self.send_current_waypoint()
            return

        if self._t0 is None:
            # Still getting into position.
            p = msg.pose.pose.position
            if self.distance((p.x, p.y, p.z), self.waypoints[0]) > 0.10:
                return
            self._t0 = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().info("in position — running the trajectory")
            return

        # Where should the trajectory be right now?
        now = self.get_clock().now().nanoseconds * 1e-9
        elapsed = now - self._t0
        due = min(int(elapsed / self.step), len(self.waypoints) - 1)

        # How far behind is the drone? If this grows, the trajectory is asking
        # for more than the drone can deliver -- give it a longer duration.
        p = msg.pose.pose.position
        lag = self.distance((p.x, p.y, p.z), self.waypoints[due])
        self._max_lag = max(self._max_lag, lag)

        while self.index <= due:
            self.send_current_waypoint()
            self.index += 1

        if elapsed >= self.duration + self.step:
            self._done = True
            self.get_logger().info(
                f"TRAJECTORY COMPLETE in {elapsed:.1f} s "
                f"(planned {self.duration:.1f} s)")
            self.get_logger().info(
                f"  worst lag behind the schedule: {self._max_lag:.3f} m")


def main():
    rclpy.init()
    node = LabTrajNode()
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
