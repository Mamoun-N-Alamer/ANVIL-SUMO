#!/usr/bin/env python3
"""Starter ROS 2 controller; only publishes to the simulation namespace /anvil.
Calibrate virtual range and reflectance thresholds in Gazebo before using it.
"""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Image
from strategy import choose_command, IR_NAMES, EDGE_NAMES

class SumoController(Node):
    def __init__(self):
        super().__init__("anvil_sim_controller")
        self.publisher = self.create_publisher(Twist, "/anvil/cmd_vel", 10)
        self.declare_parameter("white_threshold", 150.0)
        self.ir, self.edge, self.last_seen = {}, {}, {}
        self.last_state = None
        self.subs = [
            self.create_subscription(LaserScan, "/anvil/ir/" + k,
                lambda msg, key=k: self.on_range(key, msg), qos_profile_sensor_data)
            for k in IR_NAMES
        ] + [
            self.create_subscription(Image, "/anvil/edge/" + k,
                lambda msg, key=k: self.on_image(key, msg), qos_profile_sensor_data)
            for k in EDGE_NAMES
        ]
        self.timer = self.create_timer(.05, self.update)
        self.get_logger().info("Waiting for all seven simulated sensor topics.")

    def on_range(self, key, msg):
        ranges = [float(v) for v in msg.ranges
                  if math.isfinite(v) and msg.range_min <= v <= msg.range_max]
        # Finite ranges below the modeled minimum correspond to very close objects.
        if any((math.isinf(v) and v < 0) or (math.isfinite(v) and v < msg.range_min)
               for v in msg.ranges):
            value = max(0.0, msg.range_min)
        elif ranges:
            value = min(ranges)
        elif msg.ranges and all(math.isinf(v) and v > 0 for v in msg.ranges):
            value = math.inf
        else:
            return
        self.ir[key] = value
        self.last_seen[key] = time.monotonic()

    def on_image(self, key, msg):
        # Accept only known 8-bit encodings; ignore padding via step.
        encoding = msg.encoding.lower()
        channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(encoding)
        if not channels or msg.width <= 0 or msg.height <= 0:
            return
        width_bytes = msg.width * channels
        if msg.step < width_bytes or len(msg.data) < msg.step * msg.height:
            return
        samples = []
        for row in range(msg.height):
            data = msg.data[row * msg.step:row * msg.step + width_bytes]
            if channels == 1:
                samples.extend(data)
            else:
                for i in range(0, len(data), channels):
                    samples.append(sum(data[i:i+3])/3)
        if not samples:
            return
        threshold = self.get_parameter("white_threshold").value
        self.edge[key] = float(sum(samples)/len(samples)) >= threshold
        self.last_seen[key] = time.monotonic()

    def command(self, v, w):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.publisher.publish(msg)

    def update(self):
        now = time.monotonic()
        if any(now - self.last_seen.get(k, -math.inf) > .5 for k in (*IR_NAMES, *EDGE_NAMES)):
            v,w,state = 0.,0.,"WAIT_OR_STALE_SENSOR"
        else:
            v,w,state = choose_command(self.ir, self.edge)
        self.command(v,w)
        if state != self.last_state:
            self.get_logger().info(state)
            self.last_state = state

def main():
    rclpy.init()
    node = SumoController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.command(0.,0.)
            rclpy.spin_once(node, timeout_sec=.1)
            node.destroy_node()
            rclpy.shutdown()

if __name__ == "__main__":
    main()
