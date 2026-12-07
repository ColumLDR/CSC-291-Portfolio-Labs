import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_msgs.msg import UInt32

class Node_a(Node):

        #python constructor
        def __init__(self):
                super().__init__('node_a')

                #create publisher
                self.publisher = self.create_publisher(msg_type=String, topic='topic_a', qos_profile=10)

                timer_freq = 0.1 #10hz
                self.timer = self.create_timer(timer_period_sec=timer_freq, callback=self.timer_callback)

                #create subscriber
                self.subscription = self.create_subscription(msg_type=UInt32, topic='topic_b', callback=self.listener_callback, qos_profile=10)
        
        #subscriber callback Function
        def listener_callback(self, msg):
                self.get_logger().info('I heard: "%s"' % msg.data)

        #callback Function
        def timer_callback(self):
                msg = String()
                msg.data = 'Hello World!' #maybe make into some sort of easily changable varibale idk how python works
                self.publisher.publish(msg)

def main(args=None):
        rclpy.init(args=args) #initialize ROS client library

        #Create instance of our custom class node
        node_a = Node_a()

        #'spin' the node so the callback function is called
        rclpy.spin(node_a)
        node_a.destroy_node()
        #shutdown
        rclpy.shutdown()

if __name__ =='__main__':
        main()