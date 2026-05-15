import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
import math
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

class AMRControllerNode(Node):
    def __init__(self):
        super().__init__('amr_controller')
        
        # Physical constants
        self.WHEEL_DIAMETER = 0.067  
        self.TRACK_WIDTH = 0.203     
        self.TICKS_PER_REV = 900
        self.M_PER_TICK = (math.pi * self.WHEEL_DIAMETER) / self.TICKS_PER_REV

        # Odometry state
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.last_l = 0
        self.last_r = 0
        self.first_run = True
        self.last_time = self.get_clock().now()

        # IMU
        self.GZ_BIAS = 75.7 # utils/imu_avg.py
        self.GYRO_SCALE = 0.000133 # Scale for BMI160 @ 250dps
        self.ACCEL_SCALE = 0.000598 # Scale for BMI160 @ 2g

        self.ser = serial.Serial('/dev/ttyUSB0',    115200, timeout=0.1)
        self.get_logger().info('Connected to STM32')
        self.odom_pub = self.create_publisher(Odometry, 'odom/raw', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
        self.subscription = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        self.create_timer(0.02, self.read_telemetry)

    def read_telemetry(self):
        while self.ser.in_waiting > 0:
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if not line.startswith("D:"):
                    continue
                
                data = line[2:].split(',')
                if len(data) < 8: continue

                now = self.get_clock().now()
                dt = (now - self.last_time).nanoseconds / 1e9
                if dt < 0.01: dt = 0.05 # Fallback to 20Hz(STM32) if timing is off
                self.last_time = now

                cur_l, cur_r = int(data[0]), int(data[1])
                if self.first_run:
                    self.last_l, self.last_r = cur_l, cur_r
                    self.first_run = False
                    return

                # Kinematics
                dist_l = -(cur_l - self.last_l) * self.M_PER_TICK
                dist_r = (cur_r - self.last_r) * self.M_PER_TICK
                d_center = (dist_l + dist_r) / 2.0
                d_theta = (dist_r - dist_l) / self.TRACK_WIDTH

                self.x += d_center * math.cos(self.th)
                self.y += d_center * math.sin(self.th)
                self.th += d_theta
                self.last_l, self.last_r = cur_l, cur_r

                # IMU Velocity
                imu_msg = Imu()
                imu_msg.header.stamp = now.to_msg()
                imu_msg.header.frame_id = "imu_link"
                imu_msg.angular_velocity.z = (float(data[7]) - self.GZ_BIAS) * self.GYRO_SCALE
                self.imu_pub.publish(imu_msg)

                # Odometry
                odom = Odometry()
                odom.header.stamp = now.to_msg()
                odom.header.frame_id = "odom"
                odom.child_frame_id = "base_link"
                odom.pose.pose.position.x = self.x
                odom.pose.pose.position.y = self.y
                odom.pose.pose.orientation.z = math.sin(self.th / 2.0)
                odom.pose.pose.orientation.w = math.cos(self.th / 2.0)
                
                # Velocities
                odom.twist.twist.linear.x = d_center / dt
                odom.twist.twist.angular.z = d_theta / dt
                self.odom_pub.publish(odom)

            except Exception as e:
                self.get_logger().error(f"Read error: {e}")

    def cmd_vel_callback(self, msg):
        l_spd = int((msg.linear.x - msg.angular.z) * 60)
        r_spd = int((msg.linear.x + msg.angular.z) * 60)
        l_spd = max(min(l_spd, 100), -100)
        r_spd = max(min(r_spd, 100), -100)
        self.ser.write(f"M{l_spd},{r_spd}\n".encode())

def main(args=None):
    rclpy.init(args=args)
    node = AMRControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.ser.write(b"M0,0\n")
    finally:
        node.destroy_node()
        rclpy.shutdown()