import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

class VirtualRx(Node):
    def __init__(self):
        super().__init__('v_imu')
        self.subscriber = self.create_subscription(Imu,"/versa_wing/imu",self.imu_callback,10)
    def imu_callback(self, imu_msg):

        self.imu= [imu_msg.angular_velocity.x, imu_msg.angular_velocity.y, imu_msg.angular_velocity.z]
        self.get_logger().info(f'roll rate (x): {math.degrees(self.imu[0])}, pitch rate (y): {math.degrees(self.imu[1])}',throttle_duration_sec =0.5)


def main():
    rclpy.init()
    v_imu = VirtualRx()
    try:
        rclpy.spin(v_imu)
    except KeyboardInterrupt:
        v_imu.get_logger().info('Goodbye!')
    finally:
        v_imu.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
