"""Lab 7 — tune the controller.  YOU EDIT THIS FILE.

In Labs 5 and 6 you told the drone *where* to go and its own firmware
worked out how to get there. This time you take that away. You get the drone's
position, and fifty times a second you decide how fast it should be moving. The
drone does exactly what you say and nothing more.

That is a controller. Yours is a PID:

    velocity = kp * error  +  ki * (error accumulated)  +  kd * (rate of change
                                                                of error)

The target is not a single point. It is a **square wave**: every few seconds it
jumps from one side of the room to the other, and your controller has to chase
it. That is deliberate. A controller flying to one point tells you almost
nothing; the same controller chasing a step, over and over, shows you everything
-- how fast it gets there, whether it sails past, whether it rings, whether it
ever actually arrives.

You are not given good gains, and there is no formula here to apply. You change
them, fly, look at the graph, and change them again. Every run writes a plot of
the target against what the drone actually did, named after the gains that
produced it, so you can put two runs side by side and see what changed.

Two terminals. Note the bridge runs in **velocity mode** this time, which is what
puts your controller in the loop:

    Terminal 2:  ros2 launch irm_drone_ros bridge.launch.py control_mode:=velocity
    Terminal 3:  ros2 run lab_pid lab_pid

Look for the >>> TODO <<< blocks.
"""

from __future__ import annotations

import math
import os
from datetime import datetime

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

# Where each run's plot and raw data are written. This is inside your workspace,
# which lives on your own machine, so you can open the PNGs in your normal file
# browser and keep the ones worth submitting.
RUNS_DIR = os.path.expanduser("~/ros_ws/lab7_runs")


class LabPidNode(Node):
    def __init__(self):
        super().__init__("lab_pid")

        self.declare_parameter('set_kp', 1.85)
        self.declare_parameter('set_ki', 0.001)
        self.declare_parameter('set_kd', 0.15)
        # Retrieve parameter values


        self.declare_parameter('recall_set', 0) #this should let me make some saved sets to easily call from command line later
        recall = self.get_parameter('recall_set').value
        match recall:
            case 1:
                kp_val = 1.85
                ki_val = 0.001
                kd_val = 0.11
            case 2:
                kp_val = 3.0
                ki_val = 0.001
                kd_val = 0.11
            case _:
                kp_val = self.get_parameter('set_kp').value
                ki_val = self.get_parameter('set_ki').value
                kd_val = self.get_parameter('set_kd').value
        # >>> TODO 1 <<< Your gains.
        #
        # Start with kp only -- set ki and kd to 0.0 -- and get that behaving
        # before you add anything else. Change one at a time. If you change two
        # and the run improves, you have learned nothing about either.
        #
        # There is no correct answer. Part 5 of the guide is the procedure.
        self.kp = kp_val
        self.ki = ki_val
        self.kd = kd_val
        self.get_logger().info(f'Got: {kp_val}, {ki_val}, {kd_val}')
        # <<<

        # --- the target: a square wave in x. Provided, and not yours to change:
        # everyone tuning against the same signal is what makes two students'
        # plots comparable.
        self.low = -0.8              # meters
        self.high = 0.8
        self.period = 14.0           # seconds for a full low->high->low cycle
        self.altitude = 0.6          # y is held at 0, z at this height
        self.duration = 28.0         # two cycles, then land and plot

        self.cmd_pub = self.create_publisher(TwistStamped,
                                             "drone/cmd_vel_desired", 10)
        self.create_subscription(Odometry, "drone/odom", self.on_odom, 10)

        # PID bookkeeping, one set per axis. Provided -- you write the formula.
        self.integral_limit = 0.5    # meter-seconds; see anti-windup below
        self._integral = [0.0, 0.0, 0.0]
        self._prev_error = [None, None, None]
        self._prev_t = None
        self._t0 = None
        self._settle_t0 = None
        self._at_start_since = None
        self._done = False

        # The flight recorder. Every callback appends one row; at the end this
        # becomes the graph.
        self._log = {"t": [], "ref_x": [], "x": [], "cmd_vx": [], "z": []}

    # -- the part you write ----------------------------------------------------

    @staticmethod
    def pid_output(error, integral, derivative, kp, ki, kd):
        """One axis of a PID controller: the velocity to command, in m/s.

        `error`      how far off target this axis is, in meters (target - actual)
        `integral`   error added up over time, in meter-seconds
        `derivative` how fast the error is changing, in meters per second

        All three terms are worked out for you. Combine them with the gains and
        return a single number.
        """
        # >>> TODO 2 <<< Return the three terms, each scaled by its gain.
        return (kp * error) + (ki * integral) + (kd * derivative)
        # <<<

    # -- provided --------------------------------------------------------------

    def reference(self, t: float):
        """Where the drone is supposed to be at time `t`.

        A square wave in x: `high` for the first half of each period, `low` for
        the second. y and z are held still, so x is the only axis doing anything
        interesting and the graph has one story to tell.
        """
        phase = (t % self.period) / self.period
        x = self.high if phase < 0.5 else self.low
        return (x, 0.0, self.altitude)

    @staticmethod
    def distance(a, b) -> float:
        return math.sqrt((a[0] - b[0]) ** 2
                         + (a[1] - b[1]) ** 2
                         + (a[2] - b[2]) ** 2)

    def _pid_step(self, current, target, now):
        """Run your pid_output() once per axis and return three velocities."""
        dt = 0.02 if self._prev_t is None else max(now - self._prev_t, 1e-3)
        self._prev_t = now
        vel = []
        for i in range(3):
            error = target[i] - current[i]
            self._integral[i] += error * dt
            # Anti-windup. The error is large for a second or two after every
            # step, so an unbounded sum grows far past anything useful and then
            # has to be "paid back" as overshoot on the other side. Capping it
            # is what makes ki usable at all here.
            self._integral[i] = max(-self.integral_limit,
                                    min(self.integral_limit, self._integral[i]))
            if self._prev_error[i] is None:
                derivative = 0.0
            else:
                derivative = (error - self._prev_error[i]) / dt
            self._prev_error[i] = error
            vel.append(self.pid_output(error, self._integral[i], derivative,
                                       self.kp, self.ki, self.kd))
        return vel

    def _publish(self, vel, msg):
        cmd = TwistStamped()
        cmd.header.stamp = msg.header.stamp
        cmd.header.frame_id = "world"
        cmd.twist.linear.x, cmd.twist.linear.y, cmd.twist.linear.z = vel
        self.cmd_pub.publish(cmd)

    def _begin(self, now):
        """Start the clock. The integral is cleared so that whatever it built up
        while getting into position does not carry into the measured run."""
        self._t0 = now
        self._integral = [0.0, 0.0, 0.0]
        self.get_logger().info(
            f"tuning run: kp={self.kp} ki={self.ki} kd={self.kd} — "
            f"{self.duration:.0f} s, square wave "
            f"{self.low:+.1f} to {self.high:+.1f} m every "
            f"{self.period / 2:.0f} s")

    def on_odom(self, msg):
        try:
            self._on_odom(msg)
        except NotImplementedError as exc:
            self._done = True
            self.get_logger().error(f"{exc} — write it, then run this again")

    def _on_odom(self, msg):
        if self._done:
            return
        for name in ("kp", "ki", "kd"):
            if getattr(self, name) is None:
                self.get_logger().error(
                    f"{name} is still None — fill in the TODOs in lab_pid.py, "
                    f"then rerun")
                self._done = True
                return

        p = msg.pose.pose.position
        current = (p.x, p.y, p.z)
        now = self.get_clock().now().nanoseconds * 1e-9

        # --- get to the starting corner before the clock starts ---------------
        # Without this, a run begins wherever the last one happened to end, and
        # two runs with identical gains produce different numbers. Comparing
        # runs is the whole method of this lab, so every run starts from the
        # same place.
        if self._t0 is None:
            target = self.reference(0.0)
            self._publish(self._pid_step(current, target, now), msg)
            if self._settle_t0 is None:
                self._settle_t0 = now
                self.get_logger().info("moving to the start position ...")

            if abs(current[0] - target[0]) < 0.10:
                if self._at_start_since is None:
                    self._at_start_since = now
                elif now - self._at_start_since >= 1.0:
                    self._begin(now)
            else:
                self._at_start_since = None

            if self._t0 is None and now - self._settle_t0 > 20.0:
                self.get_logger().warning(
                    "could not hold the start position after 20 s — starting "
                    "anyway. Your gains may be far off; the plot will show it.")
                self._begin(now)
            return

        t = now - self._t0
        target = self.reference(t)
        vel = self._pid_step(current, target, now)
        self._publish(vel, msg)

        self._log["t"].append(t)
        self._log["ref_x"].append(target[0])
        self._log["x"].append(current[0])
        self._log["cmd_vx"].append(vel[0])
        self._log["z"].append(current[2])

        if t >= self.duration:
            self._done = True
            self.get_logger().info("run complete — writing the plot")
            self.finish()

    # -- the report ------------------------------------------------------------

    def finish(self):
        """Score the run and draw it. Safe to call twice."""
        if getattr(self, "_reported", False) or len(self._log["t"]) < 20:
            return
        self._reported = True

        import numpy as np
        from irm_drone.metrics import step_response_metrics

        t = np.array(self._log["t"])
        x = np.array(self._log["x"])
        r = np.array(self._log["ref_x"])

        # The band has to be something this drone can actually hold. On a
        # 1.6 m step, 2% is 3 cm and 5% is 8 cm; measured, it settles to about
        # 8.5 cm, so at 5% even a good tuning reports "n/a" more often than not.
        m = step_response_metrics(t, x, r, settle_band=0.08)
        if m is None:
            self.get_logger().warning(
                "no step found in the run — it may have been too short")
        else:
            for line in str(m).splitlines():
                self.get_logger().info("  " + line)

        os.makedirs(RUNS_DIR, exist_ok=True)
        stamp = datetime.now().strftime("%H%M%S")
        base = (f"kp{self.kp:g}_ki{self.ki:g}_kd{self.kd:g}_{stamp}")

        csv_path = os.path.join(RUNS_DIR, base + ".csv")
        with open(csv_path, "w") as f:
            f.write("t,ref_x,x,cmd_vx,z\n")
            for row in zip(self._log["t"], self._log["ref_x"],
                           self._log["x"], self._log["cmd_vx"],
                           self._log["z"]):
                f.write(",".join(f"{v:.4f}" for v in row) + "\n")

        png_path = os.path.join(RUNS_DIR, base + ".png")
        try:
            self._plot(t, x, r, np.array(self._log["cmd_vx"]), m, png_path)
            self.get_logger().info(f"  plot  {png_path}")
        except Exception as exc:                       # never lose a flight to a
            self.get_logger().warning(f"could not draw the plot: {exc}")
        self.get_logger().info(f"  data  {csv_path}")

    def _plot(self, t, x, r, vx, m, path):
        import warnings
        import matplotlib
        matplotlib.use("Agg")                  # no display; write straight to file
        # The container has matplotlib twice -- apt's, pulled in by rqt_plot, and
        # a newer pip one that works with NumPy 2. That makes 3D projections
        # unavailable and prints a warning saying so. These plots are 2D.
        warnings.filterwarnings("ignore", message="Unable to import Axes3D")
        import matplotlib.pyplot as plt

        fig, (ax1, ax2) = plt.subplots(
            2, 1, figsize=(10, 6), sharex=True,
            gridspec_kw={"height_ratios": [2, 1]})

        ax1.plot(t, r, color="#888", linewidth=1.5, drawstyle="steps-post",
                 label="target")
        ax1.plot(t, x, color="#d43", linewidth=1.8, label="actual")
        ax1.set_ylabel("x position (m)")
        ax1.grid(alpha=0.3)
        ax1.legend(loc="upper right")

        if m is not None:
            # Marks the step the reported numbers are measured from. The
            # settling band is deliberately not drawn: it needs a paragraph of
            # explanation and the two lines already show what matters.
            ax1.axvline(m.step_time, color="#888", linestyle=":", linewidth=1)

        ax2.plot(t, vx, color="#37a", linewidth=1.2)
        ax2.axhline(0, color="#bbb", linewidth=0.8)
        # Each step makes the error jump instantly, so the D term spikes for a
        # single sample -- often to tens of m/s. Autoscaling to that flattens
        # everything else into a line, so scale to the bulk of the signal and
        # let the spikes run off the top.
        import numpy as _np
        lim = max(1.5, 1.3 * float(_np.percentile(_np.abs(vx), 98)))
        if float(_np.abs(vx).max()) > lim:
            ax2.set_ylabel("commanded\nvx (m/s)\n(spikes clipped)")
        else:
            ax2.set_ylabel("commanded\nvx (m/s)")
        ax2.set_ylim(-lim, lim)
        ax2.set_xlabel("time (s)")
        ax2.grid(alpha=0.3)

        title = f"kp={self.kp:g}   ki={self.ki:g}   kd={self.kd:g}"
        if m is not None:
            def fmt(v, u=""):
                return "n/a" if v is None else f"{v:.2f}{u}"
            title += (f"      rise {fmt(m.rise_time, ' s')}   "
                      f"overshoot {fmt(m.overshoot_pct, ' %')}   "
                      f"settle {fmt(m.settling_time, ' s')}")
        fig.suptitle(title, fontsize=11)
        fig.tight_layout()
        fig.savefig(path, dpi=110)
        plt.close(fig)


def main():
    rclpy.init()
    node = LabPidNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass          # Ctrl-C is the normal way to stop; not an error
    finally:
        # Stopping early still gets you the graph for however far it got.
        try:
            node.finish()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
