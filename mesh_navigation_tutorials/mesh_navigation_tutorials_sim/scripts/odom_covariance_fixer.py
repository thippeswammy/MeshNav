
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

class OdomCovarianceFixer(Node):
    def __init__(self):
        super().__init__('odom_covariance_fixer')
        
        self.subscription = self.create_subscription(
            Odometry,
            '/odom_raw',
            self.listener_callback,
            10)
        
        self.publisher_ = self.create_publisher(Odometry, '/odom', 10)

    def listener_callback(self, msg):
        # Set a small non-zero covariance
        # Pose covariance (row-major 6x6)
        # 0, 7, 14, 21, 28, 35 are diagonals
        for i in [0, 7, 14, 21, 28, 35]:
            if msg.pose.covariance[i] == 0.0:
                 msg.pose.covariance[i] = 1e-3

        # Twist covariance
        for i in [0, 7, 14, 21, 28, 35]:
            if msg.twist.covariance[i] == 0.0:
                 msg.twist.covariance[i] = 1e-3

        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = OdomCovarianceFixer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
