#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class ObstaclePatrol(Node):
    def __init__(self):
        super().__init__('obstacle_patrol')
        self.speed = self.declare_parameter('speed', 0.8).value
        self.leg_seconds = self.declare_parameter('leg_seconds', 7.5).value
        topic = self.declare_parameter('topic', '/patrol_box/cmd_vel').value
        self.pub = self.create_publisher(Twist, topic, 10)
        self.direction = -1.0
        self.elapsed = 0.0
        self.dt = 0.1
        self.timer = self.create_timer(self.dt, self.tick)
        self.get_logger().info(
            f"obstacle_patrol up: speed={self.speed} m/s, leg={self.leg_seconds}s")

    def tick(self):
        self.elapsed += self.dt
        if self.elapsed >= self.leg_seconds:
            self.direction *= -1.0
            self.elapsed = 0.0
        msg = Twist()
        msg.linear.x = self.direction * self.speed
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ObstaclePatrol()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
