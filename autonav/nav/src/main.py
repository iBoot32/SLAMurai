#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import serial
import time
import math


class CmdVelSerialOdom(Node):
    def __init__(self, ser, hz=50.0):
        super().__init__('cmdvel_serial_odom')
        self.ser = ser

        qos = QoSProfile(depth=10)
        qos.reliability = QoSReliabilityPolicy.BEST_EFFORT

        self.declare_parameter('cmd_topic', '/cmd_vel')  # '/cmd_vel_safe' when the safety gate runs
        self.publisher = self.create_publisher(Odometry, '/odometry/raw', 10)
        self.subscriber = self.create_subscription(
            Twist, self.get_parameter('cmd_topic').value, self.cmd_vel_callback, qos)

        self.frame_id = "odom"
        self.child_frame_id = "base_link"

        # Current odom pose
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        
        # Current odom velocity
        self.vx = 0.0
        self.vy = 0.0
        self.vw = 0.0

        self.last_cmd = None   # time of the last command; None = already stopped
        self.create_timer(1.0 / hz, self.publish_odom)

    # Writes data via USB serial to be received by Arduino
    def cmd_vel_callback(self, msg: Twist):
        self.last_cmd = time.time()
        cmd = f"{msg.linear.x},{msg.linear.y},{msg.angular.z}\n"
        try:
            self.ser.write(cmd.encode())
        except serial.SerialTimeoutException:
            pass   # a stuck write must not freeze the odometry timer

    def publish_odom(self):
        # watchdog: no command for 0.5 s (controller crashed or stopped publishing) -> send zero velocity once
        if self.last_cmd is not None and time.time() - self.last_cmd > 0.5:
            self.last_cmd = None
            try: self.ser.write(b"0,0,0\n")
            except serial.SerialTimeoutException: pass
        # Read any available odom serial line from Arduino
        try:
            line = self.ser.readline().decode().strip()
            while self.ser.in_waiting:   # drain the backlog (the Arduino blocks on Serial.print if this side falls behind)
                line = self.ser.readline().decode().strip() or line
            if line:
                parts = line.split(',')
                if len(parts) == 6:
                    self.x = float(parts[0])   # meters
                    self.y = float(parts[1])
                    self.yaw = float(parts[2])
                    self.vx = float(parts[3])  # meters/sec
                    self.vy = float(parts[4])
                    self.vw = float(parts[5])
        except Exception:
            pass  # ignore malformed lines

        # Convert yaw -> quaternion
        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.child_frame_id = self.child_frame_id

        # Populate Pose
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        
        # 5mm std in pose, 0.1deg std orientation
        msg.pose.covariance = [
            2.5e-05, 0.0,     0.0,     0.0,     0.0,     0.0,
            0.0,     2.5e-05, 0.0,     0.0,     0.0,     0.0,
            0.0,     0.0,     1.0,     0.0,     0.0,     0.0,
            0.0,     0.0,     0.0,     1.0,     0.0,     0.0,
            0.0,     0.0,     0.0,     0.0,     1.0,     0.0,
            0.0,     0.0,     0.0,     0.0,     0.0,     3.05e-06
        ]

        # Populate Twist (Velocity)
        msg.twist.twist.linear.x = self.vx
        msg.twist.twist.linear.y = self.vy
        msg.twist.twist.linear.z = 0.0
        msg.twist.twist.angular.x = 0.0
        msg.twist.twist.angular.y = 0.0
        msg.twist.twist.angular.z = self.vw
        
        # Basic twist covariance 
        msg.twist.covariance = [0.00046, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.00026, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0019]  # vx, vy, vyaw measured, rest unfused

        self.publisher.publish(msg)

def main():
    rclpy.init()

    port = '/dev/ttyACM0'
    baud = 115200
    hz = 50.0

    ser = serial.Serial(port=port, baudrate=baud, timeout=0.01, write_timeout=0.05)

    time.sleep(3)
    ser.reset_input_buffer()

    node = CmdVelSerialOdom(ser, hz)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        ser.close()

if __name__ == '__main__':
    main()