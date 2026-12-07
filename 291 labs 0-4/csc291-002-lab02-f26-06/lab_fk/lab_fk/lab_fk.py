import rclpy
import numpy
from rclpy.node import Node
from math import cos, sin, atan2, asin, hypot, pi
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from sensor_msgs.msg import JointState
from irm_tf import *
from irm_tf import rotateX, rotateY, rotateZ, translate, rotate, transform

# =============================================================================
# ROBOTIS OMX-Follower -- 5-DOF arm (joint1..joint5)
# -----------------------------------------------------------------------------
# MODIFIED (Craig) DH, matching getT() = Rotx(a_i-1) Transx(a_i-1) Rotz(phi) Transz(d).
# Row i holds the params for T^(i-1)_i  =>  alphas[i]/as[i] are alpha_{i-1}/a_{i-1}.
#
# Frame 0 == world, so NO base transform is needed (M1 absorbs the -0.01125 / 0.0975
# base offsets). The end-effector is reached by a fixed TOOL transform applied after
# the chain -- it contains a 90 deg rotation and therefore cannot be a DH row.
#
# "phis" are constant JOINT OFFSETS (added to the live joint angle). They are not
# zero here: the URDF home pose is the rotated-"L" shape, which is NOT the DH-natural
# zero, so joints 2/3/4 carry offsets. PHI is the link-2 "kink" angle.
# =============================================================================
PHI = atan2(0.11315, 0.0415)          # ~= 69.8585 deg
A2  = hypot(0.0415, 0.11315)          # ~= 0.120520 m  (true link-2 length)

dh_params = {"alphas":      [0.0,      -pi / 2.0, 0.0,    0.0,     pi / 2.0],
                  "as":     [-0.01125,  0.0,      A2,     0.162,   0.0],
                  "ds":     [0.0975,    0.0,      0.0,    0.0,     0.0287],
                  "phis":   [0.0,      -PHI,      PHI,    pi / 2.0, 0.0]}

# Fixed transform from DH frame 5 to the end_effector_link (Trans @ Roty(-90 deg)).
omxf_tool = numpy.array([[0.0, 0.0, -1.0, 0.0],
                          [0.0, 1.0,  0.0, -0.0016],
                          [1.0, 0.0,  0.0, 0.09193],
                          [0.0, 0.0,  0.0, 1.0]])



class FK_RMP(Node):
    def __init__(self):
        super().__init__("fk_rmp")
        self.get_logger().info("In FK_RMP constructor")
        self.tf_broadcaster = TransformBroadcaster(self)
        self.fk_tfs = []
        self.joints = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.create_subscription(JointState, "joint_states", self.joints_cb, 10)
        timer_freq = 0.1
        self.create_timer(timer_freq, self.pub_tf_cb)

    def pub_tf_cb(self):
        # Refresh the timestamp every publish so tf2 does not treat the data as stale.
        now = self.get_clock().now().to_msg()
        for tf in self.fk_tfs:
            tf.header.stamp = now
            self.tf_broadcaster.sendTransform(tf)

    def joints_cb(self, msg):
        # joint_states also contains the gripper joints, so pull joint1..joint5 by
        # name instead of trusting positional order.
        name_to_pos = dict(zip(msg.name, msg.position))
        try:
            self.joints = [name_to_pos["joint%d" % k] for k in range(1, 6)]
        except KeyError:
            self.get_logger().warn("joint_states missing joint1..joint5; skipping",
                                    throttle_duration_sec=5.0)
            return

        self.fk_tfs = []
        Ts = FK(self.joints, dh_params)        # 5 link transforms, then the cumulative one

        # Cumulative pose of DH frame 5, then the fixed tool transform to the EE.
        T = Ts[-1] @ omxf_tool
        print("T (end_effector):\n{}".format(T))
        tf = convert_mat_to_tf(T)
        tf.header.frame_id = "world"
        tf.child_frame_id = "fk"
        self.fk_tfs.append(tf)


# TODO: Implement this function.
def getT(phi_i, d_i, a_iMinusOne, alpha_iMinusOne):
    """
    Returns a 4x4 transformation matrix representing the transformation
    between joint i and i-1 (modified / Craig DH convention).
    Parameters:
        phi_i: double
            Angle between x-axes of frame i and i-1 measured about z_i
        a_iMinusOne: double
            Length between frame i and frame i-1 origins along x_i-1 axis
        alpha_iMinusOne: double
            Angle between z-axes of frame i and i-1 measured about x_i-1
        d_i: double
            Length between frame i and i-1 origins along z_i axis
    Return:
        numpy.ndarray: 4x4 matrix representing T^(i-1)_i
    """
    result = numpy.array([[1.0, 0.0, 0.0, 0.0],
                           [0.0, 1.0, 0.0, 0.0],
                           [0.0, 0.0, 1.0, 0.0],
                           [0.0, 0.0, 0.0, 1.0]])
    # TODO: Implement function and return result.
    result = rotateX(alpha_iMinusOne) @ translate(a_iMinusOne,0,0) @ rotateZ(phi_i) @ translate(0,0,d_i)
    # if this doesn't work just hardcode the DH matrix
    return result


def convert_mat_to_tf(mat):
    """
    Converts a numpy.ndarray into a geometry_msgs/TransformStamped object.

    Parameters:
        mat: numpy.ndarray
            4x4 transformation matrix to convert

    Return:
        geometry_msgs.msg.TransformStamped: the equivalent transform, with
            translation and rotation (as a quaternion) filled in. The
            caller is responsible for setting header.frame_id and
            child_frame_id.
    """
    result = TransformStamped()
    result.transform.translation.x = mat[0, 3]
    result.transform.translation.y = mat[1, 3]
    result.transform.translation.z = mat[2, 3]

    # Recover roll/pitch/yaw from the rotation block.
    if (mat[2, 0] >= -1.01 and mat[2, 0] <= -0.99) or (mat[2, 0] >= 0.99 and mat[2, 0] <= 1.01):
        rot_z = 0.0
        if (mat[2, 0] >= -1.01 and mat[2, 0] <= -0.99):
            rot_y = pi / 2.0
            rot_x = rot_z + atan2(mat[0, 1], mat[0, 2])
        else:
            rot_y = -pi / 2.0
            rot_x = -rot_z + atan2(-mat[0, 1], -mat[0, 2])
    else:
        rot_y = -asin(mat[2, 0])
        rot_x = atan2(mat[2, 1] / cos(rot_y), mat[2, 2] / cos(rot_y))
        rot_z = atan2(mat[1, 0] / cos(rot_x), mat[0, 0] / cos(rot_x))

    q = quaternion_from_euler(rot_x, rot_y, rot_z)
    result.transform.rotation.x = q[0]
    result.transform.rotation.y = q[1]
    result.transform.rotation.z = q[2]
    result.transform.rotation.w = q[3]
    return result


def quaternion_from_euler(ai, aj, ak):
    """
    Converts roll/pitch/yaw Euler angles into a quaternion.

    Uses the same intrinsic ZYX (yaw-pitch-roll) convention as
    irm_tf.tf.rotate: ai is roll (about x), aj is pitch (about y), ak is
    yaw (about z).

    Parameters:
        ai: double
            Roll angle in radians
        aj: double
            Pitch angle in radians
        ak: double
            Yaw angle in radians

    Return:
        numpy.ndarray: quaternion as [x, y, z, w]
    """
    ai /= 2.0
    aj /= 2.0
    ak /= 2.0
    ci = cos(ai)
    si = sin(ai)
    cj = cos(aj)
    sj = sin(aj)
    ck = cos(ak)
    sk = sin(ak)
    cc = ci * ck
    cs = ci * sk
    sc = si * ck
    ss = si * sk
    q = numpy.empty((4, ))
    q[0] = cj * sc - sj * cs
    q[1] = cj * ss + sj * cc
    q[2] = cj * cs - sj * sc
    q[3] = cj * cc + sj * ss
    return q


# TODO: Implement this function.
def FK(joints, params, EE_row=False):
    """
    Returns the forward-kinematics transforms for a serial arm given joint angles.

    Parameters:
        joints: list
            A list of joint positions in radians
        params: dict
            A dictionary containing the DH parameters for the robot
        EE_row: bool
            True if the end effector is a row in the DH table and needs a 0.0
            appended to the joint list, False otherwise.

    Return:
        list of numpy.ndarray -- one local T^(i-1)_i per row, with the cumulative
        base->tip transform appended as the last element.
    """
    joints = list(joints)                       # copy: never mutate the caller's list
    if EE_row:
        joints.append(0.0)

    T = numpy.array([[1.0, 0.0, 0.0, 0.0],
                      [0.0, 1.0, 0.0, 0.0],
                      [0.0, 0.0, 1.0, 0.0],
                      [0.0, 0.0, 0.0, 1.0]])
    result = []

    """
    Loop through the DH parameters and, for each row i:
      1) Add the joint's live angle to its constant DH offset (params["phis"][i])
         to get phi.
      2) Call getT(...) to compute T^(i-1)_i.
      3) Update the cumulative transform T = T @ T^(i-1)_i.
      4) Append T^(i-1)_i to result.

    After the loop, append the final cumulative T to result.
    """
    for i in range(len(joints)):
        phi = joints[i] + params["phis"][i]
        T_im = getT(phi,params["ds"][i],params["as"][i],params["alphas"][i]) #what else do I need to pass to the getT???
        T = T @ T_im
        result.append(T_im)
    result.append(T)

    return result


def main():
    rclpy.init()
    fk_rmp = FK_RMP()
    rclpy.spin(fk_rmp)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
