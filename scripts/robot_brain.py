#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Imu
import math

class HumanoidBrain(Node):
    def __init__(self):
        super().__init__('humanoid_brain')
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.get_logger().info('Humanoid Brain Started (Monitoring Surroundings & Balance)...')

    def scan_callback(self, msg: LaserScan):
        front_ranges = msg.ranges[0:30] + msg.ranges[-30:]
        valid_ranges = [r for r in front_ranges if not math.isinf(r) and not math.isnan(r)]
        if valid_ranges:
            min_dist = min(valid_ranges)
            if min_dist < 0.8:
                self.get_logger().warn(f'OBSTACLE DETECTED! Distance: {min_dist:.2f}m -> Stopping / Turning')
            else:
                self.get_logger().info(f'Path Clear (Front: {min_dist:.2f}m)')

    def imu_callback(self, msg: Imu):
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z
        pitch = math.atan2(-ax, math.sqrt(ay*ay + az*az)) * 180.0 / math.pi
        if abs(pitch) > 15.0:
            self.get_logger().error(f'BALANCE ALERT! Pitch: {pitch:.1f}° -> Triggering Recovery Actuators!')

def main(args=None):
    rclpy.init(args=args)
    node = HumanoidBrain()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
