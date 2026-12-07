import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_msgs.msg import UInt32


class Node_c(Node):

        #python constructor
        def __init__(self):
                super().__init__('node_c')

                #create subscriber
                self.subscription = self.create_subscription(msg_type=String, topic='topic_a', callback=self.listener_callback, qos_profile=10)
                self.subscription = self.create_subscription(msg_type=UInt32, topic='topic_b', callback=self.listener_callback, qos_profile=10)
        #subscriber callback Function
        def listener_callback(self, msg):
                self.get_logger().info('I heard: "%s"' % msg.data)


def main(args=None):
        rclpy.init(args=args) #initialize ROS client library

        #Create instance of our custom class node
        node_c = Node_c()

        #'spin' the node so the callback function is called
        rclpy.spin(node_c)
        node_c.destroy_node()
        #shutdown
        rclpy.shutdown()

if __name__ =='__main__':
        main()