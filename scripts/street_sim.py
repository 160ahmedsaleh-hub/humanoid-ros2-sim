#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from nav_msgs.msg import Path
from geometry_msgs.msg import TransformStamped, PoseStamped
from tf2_ros import TransformBroadcaster
import math, random

class StreetSim(Node):
    def __init__(self):
        super().__init__('street_sim')
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'visualization_marker_array', 10)
        self.path_pub = self.create_publisher(Path, 'robot_path', 10)
        self.scan_pub = self.create_publisher(LaserScan, 'scan', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.t = 0.0
        self.x, self.y, self.yaw = 0.0, 0.0, 0.0
        self.path = Path()
        self.path.header.frame_id = 'odom'
        self.obstacles = self.spawn_obstacles()
        self.dyn_obs = [3.5, -2.0, 0.8]  # [x, y, speed] متحرك
        self.timer = self.create_timer(0.05, self.update)
        self.get_logger().info('Full Street Simulation Started!')

    def spawn_obstacles(self):
        return [(random.uniform(1.0, 6.0), random.uniform(-3.0, 3.0)) for _ in range(8)]

    def update(self):
        dt = 0.05
        self.t += dt

        # تحريك العائق المتحرك
        self.dyn_obs[1] += self.dyn_obs[2] * dt
        if abs(self.dyn_obs[1]) > 3.0:
            self.dyn_obs[2] *= -1

        all_obs = self.obstacles + [(self.dyn_obs[0], self.dyn_obs[1])]

        # فحص أقرب عائق قدام الروبوت
        avoid = False
        for ox, oy in all_obs:
            dx, dy = ox - self.x, oy - self.y
            dist = math.hypot(dx, dy)
            angle = (math.atan2(dy, dx) - self.yaw + math.pi) % (2 * math.pi) - math.pi
            if dist < 1.2 and abs(angle) < 0.7:
                avoid = True
                break

        if avoid:
            self.yaw += 0.9 * dt
            speed = 0.0
            self.get_logger().warn('Obstacle! Turning...', throttle_duration_sec=1.0)
        else:
            speed = 0.5
            self.x += speed * math.cos(self.yaw) * dt
            self.y += speed * math.sin(self.yaw) * dt
            if self.x > 7.0 or abs(self.y) > 4.0:
                self.x, self.y, self.yaw = 0.0, 0.0, 0.0
                self.path.poses.clear()
                self.obstacles = self.spawn_obstacles()

        now = self.get_clock().now().to_msg()

        # TF للروبوت
        tf = TransformStamped()
        tf.header.stamp = now
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.translation.z = 0.96
        tf.transform.rotation.z = math.sin(self.yaw / 2.0)
        tf.transform.rotation.w = math.cos(self.yaw / 2.0)
        self.tf_broadcaster.sendTransform(tf)

        # حركة المفاصل
        js = JointState()
        js.header.stamp = now
        swing = 0.4 * math.sin(self.t * 4.0) if speed > 0 else 0.0
        js.name = [
            'neck_joint', 'l_shoulder_joint', 'l_elbow_joint',
            'r_shoulder_joint', 'r_elbow_joint', 'l_hip_joint',
            'l_knee_joint', 'l_ankle_joint', 'r_hip_joint',
            'r_knee_joint', 'r_ankle_joint'
        ]
        js.position = [
            0.2 * math.sin(self.t), -swing, -0.3,
            swing, -0.3, swing, max(0.0, -swing * 1.2), 0.0,
            -swing, max(0.0, swing * 1.2), 0.0
        ]
        self.joint_pub.publish(js)

        # رسم المسار
        ps = PoseStamped()
        ps.header.stamp = now
        ps.header.frame_id = 'odom'
        ps.pose.position.x = self.x
        ps.pose.position.y = self.y
        ps.pose.position.z = 0.05
        self.path.poses.append(ps)
        if len(self.path.poses) > 400:
            self.path.poses.pop(0)
        self.path.header.stamp = now
        self.path_pub.publish(self.path)

        # محاكاة أشعة LiDAR LD06
        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = 'lidar_link'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = (2 * math.pi) / 180.0
        scan.range_min = 0.12
        scan.range_max = 6.0
        ranges = []
        for i in range(180):
            ray_ang = self.yaw + scan.angle_min + i * scan.angle_increment
            min_r = 6.0
            for ox, oy in all_obs:
                dx, dy = ox - self.x, oy - self.y
                proj = dx * math.cos(ray_ang) + dy * math.sin(ray_ang)
                perp = abs(-dx * math.sin(ray_ang) + dy * math.cos(ray_ang))
                if proj > 0 and perp < 0.25 and proj < min_r:
                    min_r = proj
            ranges.append(min_r)
        scan.ranges = ranges
        self.scan_pub.publish(scan)

        # رسم العوائق (ثابتة أحمر + متحرك أزرق)
        ma = MarkerArray()
        for i, (ox, oy) in enumerate(all_obs):
            m = Marker()
            m.header.frame_id = 'odom'
            m.header.stamp = now
            m.id = i
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = ox
            m.pose.position.y = oy
            m.pose.position.z = 0.5
            m.scale.x = m.scale.y = 0.4
            m.scale.z = 1.0
            if i == len(all_obs) - 1:
                m.color.r, m.color.g, m.color.b = 0.1, 0.5, 1.0
            else:
                m.color.r, m.color.g, m.color.b = 1.0, 0.2, 0.2
            m.color.a = 0.9
            ma.markers.append(m)
        self.marker_pub.publish(ma)

def main(args=None):
    rclpy.init(args=args)
    node = StreetSim()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
