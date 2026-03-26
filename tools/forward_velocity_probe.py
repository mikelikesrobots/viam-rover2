#!/usr/bin/env python3

import argparse
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Int64


class ForwardVelocityProbe(Node):
    def __init__(self, speed_mps, target_distance_m, settle_time_s):
        super().__init__("forward_velocity_probe")

        self.speed_mps = float(speed_mps)
        self.target_distance_m = float(target_distance_m)
        self.settle_time_s = float(settle_time_s)
        self.command_duration_s = self.target_distance_m / self.speed_mps

        self.cmd_pub = self.create_publisher(TwistStamped, "/rover2_base_controller/cmd_vel", 10)
        self.create_subscription(Odometry, "/rover2_base_controller/odom", self.on_odom, 100)
        self.create_subscription(
            Int64, "/rover2_base_controller/left_encoder_ticks", self.on_left_ticks, 100
        )
        self.create_subscription(
            Int64, "/rover2_base_controller/right_encoder_ticks", self.on_right_ticks, 100
        )

        self.odom_start_x = None
        self.odom_current_x = None

        self.left_tick_start = None
        self.right_tick_start = None
        self.left_tick_current = None
        self.right_tick_current = None

        self.phase = "settle"
        self.start_monotonic = time.monotonic()
        self.command_start_monotonic = self.start_monotonic + self.settle_time_s
        self.command_stop_monotonic = self.command_start_monotonic + self.command_duration_s
        self.command_actual_start = None
        self.command_actual_stop = None
        self.finished = False

        self.timer = self.create_timer(0.02, self.on_timer)

    def publish_cmd(self, linear_x):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(linear_x)
        msg.twist.linear.y = 0.0
        msg.twist.linear.z = 0.0
        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = 0.0
        self.cmd_pub.publish(msg)

    def on_odom(self, msg):
        self.odom_current_x = float(msg.pose.pose.position.x)
        if self.phase == "forward" and self.odom_start_x is None:
            self.odom_start_x = self.odom_current_x

    def on_left_ticks(self, msg):
        self.left_tick_current = msg.data
        if self.phase == "forward" and self.left_tick_start is None:
            self.left_tick_start = msg.data

    def on_right_ticks(self, msg):
        self.right_tick_current = msg.data
        if self.phase == "forward" and self.right_tick_start is None:
            self.right_tick_start = msg.data

    def on_timer(self):
        now = time.monotonic()

        if now < self.command_start_monotonic:
            self.phase = "settle"
            self.publish_cmd(0.0)
            return

        if now < self.command_stop_monotonic:
            if self.phase != "forward":
                self.phase = "forward"
                self.command_actual_start = time.monotonic()
                self.get_logger().info(
                    f"Starting forward command: vx={self.speed_mps:.3f} m/s, "
                    f"duration={self.command_duration_s:.3f} s"
                )
            self.publish_cmd(self.speed_mps)
            return

        if not self.finished:
            self.phase = "stop"
            self.publish_cmd(0.0)
            self.command_actual_stop = time.monotonic()
            self.finished = True
            self.print_summary()
            raise SystemExit(0)

    def print_summary(self):
        cmd_duration_actual = float("nan")
        if self.command_actual_start is not None and self.command_actual_stop is not None:
            cmd_duration_actual = self.command_actual_stop - self.command_actual_start

        odom_distance = float("nan")
        if self.odom_start_x is not None and self.odom_current_x is not None:
            odom_distance = self.odom_current_x - self.odom_start_x

        left_ticks = float("nan")
        right_ticks = float("nan")
        if self.left_tick_start is not None and self.left_tick_current is not None:
            left_ticks = self.left_tick_current - self.left_tick_start
        if self.right_tick_start is not None and self.right_tick_current is not None:
            right_ticks = self.right_tick_current - self.right_tick_start

        print("\n--- Forward Velocity Probe Results ---")
        print(f"Commanded speed:                 {self.speed_mps:.4f} m/s")
        print(f"Target distance:                 {self.target_distance_m:.4f} m")
        print(f"Nominal command duration:        {self.command_duration_s:.4f} s")
        print(f"Actual command duration:         {cmd_duration_actual:.4f} s")
        print()
        print(f"Odom distance:                   {odom_distance:.4f} m")
        print()
        print(f"Left encoder ticks:              {left_ticks}")
        print(f"Right encoder ticks:             {right_ticks}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--speed", type=float, default=0.10, help="Forward command speed in m/s")
    parser.add_argument(
        "--distance", type=float, default=0.50, help="Target command distance in meters"
    )
    parser.add_argument(
        "--settle-time",
        type=float,
        default=1.0,
        help="Seconds to wait at rest before commanding forward motion",
    )
    args = parser.parse_args()

    if args.speed <= 0.0:
        raise ValueError("--speed must be > 0")
    if args.distance <= 0.0:
        raise ValueError("--distance must be > 0")

    rclpy.init()
    node = ForwardVelocityProbe(args.speed, args.distance, args.settle_time)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        try:
            node.publish_cmd(0.0)
            node.publish_cmd(0.0)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
