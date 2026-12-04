#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


class MockSensorPublisher(Node):
    def __init__(self):
        super().__init__('mock_sensor_publisher')
        self.odom_pub = self.create_publisher(Odometry, '/wheel/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.tf_broadcaster = StaticTransformBroadcaster(self)

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_footprint'
        t.child_frame_id = 'base_link'
        t.transform.translation.z = 0.15
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

        self.t = 0.0
        self.timer = self.create_timer(0.05, self.publish_data)

    def publish_data(self):
        now = self.get_clock().now().to_msg()
        self.t += 0.05

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = 2.0 * math.sin(0.2 * self.t)
        odom.pose.pose.position.y = 2.0 * (1.0 - math.cos(0.2 * self.t))
        # FIX: orientation was never set -> quaternion (0,0,0,0), which is not a
        # valid rotation. Heading on this circle is yaw = omega * t = 0.2 * t.
        yaw = 0.2 * self.t
        odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
        odom.twist.twist.linear.x = 0.4
        odom.twist.twist.angular.z = 0.2
        odom.pose.covariance[0] = 0.05
        odom.pose.covariance[7] = 0.05
        odom.pose.covariance[35] = 0.02
        # FIX: twist covariance was all zeros ("infinitely certain"), which made
        # the EKF inject artificial noise (indices 6/7/11 warnings).
        odom.twist.covariance[0] = 0.01    # vx
        odom.twist.covariance[7] = 0.01    # vy
        odom.twist.covariance[35] = 0.02   # vyaw
        self.odom_pub.publish(odom)

        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = 'imu_link'
        imu.angular_velocity.z = 0.2
        imu.linear_acceleration.x = 0.02
        imu.orientation.w = 1.0
        # This mock IMU has no real orientation estimate; per sensor_msgs/Imu
        # convention, covariance[0] = -1 marks orientation as "not provided".
        imu.orientation_covariance[0] = -1.0
        imu.angular_velocity_covariance[8] = 0.01
        self.imu_pub.publish(imu)


def main():
    rclpy.init()
    node = MockSensorPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:  # clean Ctrl-C (no traceback)
        pass
    try:
        node.destroy_node()
    except (Exception, KeyboardInterrupt):  # 2nd SIGINT forwarded by ros2 launch
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()