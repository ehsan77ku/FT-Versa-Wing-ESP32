import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64
from versa_wing_sim.pid import PIDController


class VirtualRx(Node):
    def __init__(self):
        super().__init__('v_imu')
        self.subscriber = self.create_subscription(Imu,"/versa_wing/imu",self.imu_callback,10)
        self.pitch_cmd = self.create_subscription(Float64,"/versa_wing/pitch_cmd",self.pitch_callback,10)

        self.left_elevon = self.create_publisher(Float64,"/versa_wing/left_elevon",10)
        self.right_elevon = self.create_publisher(Float64,"/versa_wing/right_elevon",10)

        self.pitch_setpoint = 0.0
        self.dt = None
        self.pre_time = None
        self.roll_controller = PIDController(0.1,0,0,0.5,-0.5)
        self.pitch_controller = PIDController(0.5,0,0,0.5,-0.5)

    def pitch_callback(self,pitch):
        self.pitch_setpoint = pitch.data

    def imu_callback(self, imu_msg):

        self.imu= [imu_msg.angular_velocity.x, imu_msg.angular_velocity.y, imu_msg.angular_velocity.z]
        current_time = imu_msg.header.stamp.sec + imu_msg.header.stamp.nanosec * 10**-9

        if self.pre_time is None:
            self.pre_time = current_time
            return
        else:
            self.dt = (current_time) - self.pre_time

        if self.dt <= 0:
            self.pre_time = current_time
            return

        roll_error = 0.0 - self.imu[0]
        roll_correction = self.roll_controller.update(roll_error,self.dt)
        pitch_error = self.pitch_setpoint - self.imu[1]
        pitch_correction = self.pitch_controller.update(pitch_error,self.dt)

        self.get_logger().info(f'dt : {self.dt}, roll rate (x): {math.degrees(self.imu[0])}, \
                               pitch rate (y): {math.degrees(self.imu[1])}, roll_correction: {roll_correction}, \
                               pitch_correction: {pitch_correction} ',throttle_duration_sec =0.5)
        # Here the signs are swapped because in this world positive angle means edge up.
        left = pitch_correction - roll_correction
        left = min(max(left,-0.5),0.5)
        right = pitch_correction + roll_correction
        right = min(max(right,-0.5),0.5)

        self.elevon_command(left,right)
        self.pre_time = current_time

    def elevon_command(self,left_angle,right_angle):
        left_cmd = Float64()
        left_cmd.data = left_angle
        right_cmd = Float64()
        right_cmd.data = right_angle
        self.left_elevon.publish(left_cmd)
        self.right_elevon.publish(right_cmd)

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
