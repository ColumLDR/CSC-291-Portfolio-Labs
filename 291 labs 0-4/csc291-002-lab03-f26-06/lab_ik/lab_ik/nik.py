import rclpy
from math import pi
import numpy as np
from numpy import array
from numpy.random import uniform
from numpy.linalg import pinv, norm
import rclpy.publisher
import rclpy.time
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose


# --- ROBOTIS OMX Follower (omx_f) link offsets ------
# joint i maps frame i-1 -> frame i by Trans(OFFSETS[i]) * R_axis(theta_i)
# (every URDF joint origin has rpy = 0, so there is no fixed rotation to carry).
OFFSETS = [
    array([-0.01125, 0.0,     0.034  ]),   # joint1  (about z)
    array([ 0.0,     0.0,     0.0635 ]),   # joint2  (about y)
    array([ 0.0415,  0.0,     0.11315]),   # joint3  (about y)
    array([ 0.162,   0.0,     0.0    ]),   # joint4  (about y)
    array([ 0.0287,  0.0,     0.0    ]),   # joint5  (about x)
]
AXES = ['z', 'y', 'y', 'y', 'x']
EE_OFFSET = array([0.09193, -0.0016, 0.0])  # link5 -> end_effector_link (fixed)


def Rx(t):
    c, s = np.cos(t), np.sin(t)
    return array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(t):
    c, s = np.cos(t), np.sin(t)
    return array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(t):
    c, s = np.cos(t), np.sin(t)
    return array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


ROT = {'x': Rx, 'y': Ry, 'z': Rz}
UNIT = {'x': array([1., 0, 0]), 'y': array([0, 1., 0]), 'z': array([0, 0, 1.])}


def displace_angle(a: float, b: float) -> float:
    """
    Displaces angle `a` by `b` radians, wrapping the result to [-pi, pi].

    a + b + pi -> add the angles, shift so the minimum is 0
    % (2 * pi)  -> wrap into [0, 2pi]
    - pi        -> shift back into [-pi, pi]
    """
    return (a + b + pi) % (2 * pi) - pi


def pub_joint_state(q: array, time: rclpy.time.Time, pub: rclpy.publisher.Publisher):
    # Make a JointState from q and publish it (RViz will move the arm).
    joint_state = JointState()
    joint_state.header.stamp = time.to_msg()
    joint_state.name = ["joint1", "joint2", "joint3", "joint4", "joint5"]
    joint_state.position = np.asarray(q, dtype=float).tolist()
    pub.publish(joint_state)


class NIK(Node):

    def __init__(self, pose_desired: Pose, q_seed=None):
        super().__init__('nik')
        self.get_logger().info('NIK Node Started')

        # Make Publisher
        self.pub = self.create_publisher(JointState, "joint_states", 10)

        # Setup fields
        self.pose_desired = pose_desired

        # Run Newton's algorithm for Numerical IK (optionally from a seed)
        self.sol = self.newtons(q_seed=q_seed, pause=False)

        # If a solution was found, then publish the configuration
        if self.sol is not None:
            pub_joint_state(self.sol, self.get_clock().now(), self.pub)

    def FK(self, q: array) -> array:
        """
        Forward kinematics: joint angles -> end-effector position [x, y, z].

        Walks the URDF transform chain from the base to the tool tip:
            p <- p + R * OFFSETS[i];   R <- R * R_axis(theta_i)
        and finally applies the fixed tool offset.  (Position only -- this is a
        5-DOF arm, so we solve for the tip location, not full orientation.)
        """
        R = np.eye(3)
        p = np.zeros(3)
        for i in range(5):
            p = p + R @ OFFSETS[i]
            R = R @ ROT[AXES[i]](q[i])
        return p + R @ EE_OFFSET

    def get_j_inv(self, q: array) -> array:
        """
        Pseudo-inverse of the 3x5 position Jacobian at configuration q.

        Uses the geometric Jacobian: for revolute joint i with axis z_i (base
        frame) and a point p_i on that axis, the tip's linear velocity from that
        joint is z_i x (p_e - p_i).
        """
        R = np.eye(3)
        p = np.zeros(3)
        zs, ps = [], []
        for i in range(5):
            p = p + R @ OFFSETS[i]
            zs.append(R @ UNIT[AXES[i]])   # joint axis in the base frame
            ps.append(p.copy())            # a point on that axis
            R = R @ ROT[AXES[i]](q[i])
        p_e = p + R @ EE_OFFSET

        J = np.zeros((3, 5))
        for i in range(5):
            J[:, i] = np.cross(zs[i], p_e - ps[i])
        return array(pinv(J))

    # TODO: Implement Newton's method
    def newtons(self, q_seed=None, pause=False):
        """
        Uses Newton's method to find the joint angles that reach the desired
        tool-tip position.

        The update each iteration is  q <- q + J^+(q) e,  where
            e   = p_desired - FK(q)      (the position error, a 3-vector)
            J^+ = self.get_j_inv(q)      (pseudo-inverse of the position Jacobian)
        Use displace_angle() to add the step to each joint (keeps angles in
        [-pi, pi]).  Stop when ||e|| is small, or after max_iterations.

        q_seed: optional starting configuration.  If given, start Newton's method
                from it; otherwise start from a random configuration.  Because the
                arm is redundant, the seed decides WHICH solution you converge to
                (and how fast) -- see examples.py.

        Returns:
        --------
        array
            The joint angles [t1, t2, t3, t4, t5] that reach the desired
            position, or None if a solution could not be found.
        """
        # Get the desired pose as an array (makes + and - easier)
        pose_desired_array = array([self.pose_desired.position.x,
                                    self.pose_desired.position.y,
                                    self.pose_desired.position.z])

        # Threshold on ||e|| (metres) for declaring success
        e_thr = 0.001

        # TODO: Initialize q. If q_seed is not None, start from it (as an array);
        #       otherwise use a random configuration (uniform(-pi, pi, 5)).
        if(q_seed.any() != None):
            q = q_seed
        else:
            q = uniform(-pi, pi, 5)
        # TODO: Compute the initial error e
        e = pose_desired_array - self.FK(q)

        # Record ||e|| each iteration so you can plot convergence later.
        # (Leave these -- they work once q and e above are filled in.)
        self.err_history = [norm(e)]

        # Iteration counter so the loop below can't spin forever
        it_count = 0
        max_iterations = 1000
        q_next = np.array([0.0,0.0,0.0,0.0,0.0]) # check: float instead of int

        # TODO: Add the success condition to the loop guard.
        while it_count < max_iterations and e.all() > e_thr:
            """Main loop for Newton's method"""
            # TODO: Compute the Newton step and the new configuration.
            #   1. get the Jacobian pseudo-inverse at q  (self.get_j_inv)
            #   2. multiply it by the current error e     -> the joint movement
            #   3. add the movement to q with displace_angle (per joint)
            # q_next = ...   (this may take a couple of lines)
            jac = self.get_j_inv(q)
            j_mov = jac @ e
            for i in range(len(q)):
                q_next[i] = displace_angle(j_mov[i], q[i])
        
            # Update q to the new configuration (as an array, even if q_next is a list)
            q = array(q_next, dtype=float)

            # TODO: Recompute the error at the new q
            e = pose_desired_array - self.FK(q_next)

            self.err_history.append(norm(e))

            # For debugging: publish each step and wait for a keypress
            if pause:
                pub_joint_state(q, self.get_clock().now(), self.pub)
                input("Press Enter to continue...")

            # Increment the iteration count
            it_count += 1

        # If we ran out of iterations, report failure
        if it_count >= max_iterations:
            print("No solution found after %s iterations!" % max_iterations)
            return None

        # Otherwise, report success and return the solution
        print("Converged in %d iterations (final error %.2e m)" % (it_count, norm(e)))
        return q


def main(args=None):
    rclpy.init(args=args)

    p = Pose()
    p.position.x = 0.20
    p.position.y = 0.00
    p.position.z = 0.15

    nik = NIK(pose_desired=p)

    rclpy.spin(nik)

    nik.destroy_node()
    rclpy.shutdown()
