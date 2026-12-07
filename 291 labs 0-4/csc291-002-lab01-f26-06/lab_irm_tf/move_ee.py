import rclpy
import numpy as np
from math import pi
from rclpy.node import Node
from irm_tf import *

from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException


class MoveEE(Node):
    def __init__(self):
        super().__init__('move_ee')

        self.done = False

        self.publisher_ = self.create_publisher(TFSequence, '/ee_sequence', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.timer = self.create_timer(0.1, self.on_timer)

        # =====================================================================
        # STUDENT SECTION
        # =====================================================================
        # Define the sequence of transforms you want the robot to execute.
        #
        # Each step is a tuple:  (matrix, desc)
        #   matrix - a 4x4 transform matrix built with the helpers below
        #   desc  - a short string describing the step (shown in logs)
        #
        # Available helpers:
        #   translate(x, y, z)        - move along axes (meters)
        #   rotateX(rad)              - rotate about the end-effector X axis
        #   rotateY(rad)              - rotate about the end-effector Y axis
        #   rotateZ(rad)              - rotate about the end-effector Z axis
        #
        # Each transform is RELATIVE to the end-effector's pose at the moment
        # that step executes. The bridge node (lab_tf.py) handles all the math.
        #
        # Special descs (matrix is ignored -- use np.eye(4) as a placeholder):
        #   "home"   - move the robot to its home/zero configuration
        #   "open"   - open the gripper
        #   "close"  - close the gripper
        #
        # Example sequence:
        #   self.sequence = [
        #       (translate(0.0,  0.0,  0.05), "move up 5cm"),
        #       (translate(0.05, 0.0,  0.0 ), "move forward"),
        #       (rotateZ(pi / 4), "rotate 45 deg"),
        #       (np.eye(4), "return home"),   # desc = "home"
        #   ]
        #   # To use the "home" special desc, write: (np.eye(4), "home")
        # =====================================================================

        """
        Pick up an object, lift it, and rotate it to show the bottom, then release it.
        Below is an example sequence
        self.sequence = [
            # (np.eye(4), "home"),
            (np.eye(4), "home"),
            (np.eye(4), "open"),
            (translate(0.0, 0.0, -0.11), "move down 11cm"),
            (np.eye(4), "close"),
            (translate(0.0, 0.0, 0.1), "move up 10cm"),
            (translate(-0.2, 0.0, 0.0), "pull back 20cm"),
            (rotateX(pi / 2), "rotate 90 deg about X"),
            (translate(0.0, 0.0, -0.1), "move down 10cm"),
            (np.eye(4), "open"),
            #(translate(-0.2, 0.0, 0.1), "back away 20cm"),
        ]"""


        """ TODO: Students - Create a sequence of transformation matrices to move the end-effector (ee).
         Each tf in the sequence is executed RELATIVE to the ee's current pose at that moment.
         Note that rotations only rotate the ee, and they are about the ee's x-axis.
         The form is (matrix, "desc"), where "desc" is a short string describing the step and
         matrix is a 4x4 numpy array. There are also special descs you can use for convenience:
            "open" - open the gripper, matrix is ignored
            "close" - close the gripper, matrix is ignored
            "home" - move to the home configuration, matrix is ignored
         Example:
         self.sequence = [
            (translate(0.0,  0.0,  0.05), "move up 5cm"),
            (np.eye(4), "open"),
            (translate(0.05, 0.0,  0.0 ), "move forward"),
            (np.eye(4), "close"),
            (translate(0.0, 0.0, 0.1), "lift"),
            (rotateZ(pi / 4), "rotate 45 deg"),
            (translate(0.0, 0.0, -0.1), "sit down"),
            (np.eye(4), "open"),
            (np.eye(4), "home"),
         ]
        """
        self.sequence = [     (np.eye(4),                   "home"),
                            (np.eye(4),                   "open"),
                            (translate(0.03, 0.0, -0.15),  "move down 14cm"),
                            (np.eye(4),                   "close"),
                            (translate(-0.08, 0.0,  0.15),  "lift 15cm"),
                            (translate(-0.12, -0.12,  0.0),  "Move forward and right 2 cm"),
                            (np.eye(4),                   "open"),
                            (np.eye(4),                   "home"),
        ]
            
    

    def on_timer(self):
        try:
            # Wait for TF to be ready so we can print the current pose.
            t = self.tf_buffer.lookup_transform(
                'world',
                'end_effector_link',
                rclpy.time.Time()
            )
            T_current = mat_from_transform(t)
            self.get_logger().info(f'Current end-effector pose:\n{T_current}')

            # Build and publish the sequence message.
            seq_msg = TFSequence()
            #seq_msg.header.frame_id = 'world'
            #seq_msg.header.stamp = self.get_clock().now().to_msg()

            for matrix, desc in self.sequence:
                self.get_logger().info(f'Adding step "{desc}" with transform:\n{matrix}')
                step = TFMatrix()
                step.desc = str(desc)
                step.matrix = list(np.asarray(matrix).flatten().astype(float))
                seq_msg.mats.append(step)

            self.publisher_.publish(seq_msg)
            self.get_logger().info(
                f'Published sequence of {len(self.sequence)} step(s) to /ee_sequence'
            )

            self.timer.cancel()
            self.done = True

        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().warn(
                f'Waiting for TF tree to populate: {e}', throttle_duration_sec=1.0
            )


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


def main():
    rclpy.init()
    node = MoveEE()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
