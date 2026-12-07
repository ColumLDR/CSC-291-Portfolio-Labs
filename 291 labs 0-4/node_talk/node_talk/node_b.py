import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_msgs.msg import UInt32
# TODO: part 3 step 5

class Node_b(Node):

        #python constructor
        def __init__(self):
                super().__init__('node_b')
                #create publisher
                self.publisher = self.create_publisher(msg_type=UInt32, topic='topic_b', qos_profile=10)
            
                timer_freq = 0.1 #10hz
                self.timer = self.create_timer(timer_period_sec=timer_freq, callback=self.timer_callback)

                self.count = 0

                #create subscriber
                self.subscription = self.create_subscription(msg_type=String, topic='topic_a', callback=self.listener_callback, qos_profile=10)

        #subscriber callback Function
        def listener_callback(self, msg):
                self.get_logger().info('I heard: "%s"' % msg.data)

        #callback Function
        def timer_callback(self):
                
                msg = UInt32()
                msg.data = self.count
                self.publisher.publish(msg)      
                self.count += 1  


def main(args=None):
        rclpy.init(args=args) #initialize ROS client library

        #Create instance of our custom class node
        node_b = Node_b()

        #'spin' the node so the callback function is called
        rclpy.spin(node_b)
        node_b.destroy_node()
        #shutdown
        rclpy.shutdown()

if __name__ =='__main__':
        main()