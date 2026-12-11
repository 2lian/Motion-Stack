"""Headless replacement for motion_stack's ``mini_sim`` (replication helper, not upstream).

``mini_sim`` teleports position-controlled joints instantly onto the command, so the
synchronisation logic is never exercised. This node instead moves every joint towards its
last commanded angle at a bounded speed. One limb (``slow_leg``) is made slower by
``slow_factor`` to emulate a weak / lagging limb, which is the situation the paper's
hypersphere trajectory clamping is designed for.

Topics (global namespace, same as mini_sim with MS_simu_mode:=true):
    sub /joint_commands  (sensor_msgs/JointState)  commands from all lvl1 nodes
    pub /joint_states    (sensor_msgs/JointState)  simulated sensor feedback

Joint names of moonbot_zero are ``joint<leg>_<index>``.
"""

import sys

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from motion_stack.ros2.communication import lvl1 as comms


class RateLimitedSim(Node):
    def __init__(self):
        super().__init__("rate_limited_sim")
        self.declare_parameter("rate", 100.0)
        self.declare_parameter("max_speed", 0.6)  # rad/s
        self.declare_parameter("slow_leg", 3)
        self.declare_parameter("slow_factor", 1.0 / 3.0)
        self.rate = self.get_parameter("rate").value
        self.max_speed = self.get_parameter("max_speed").value
        self.slow_leg = int(self.get_parameter("slow_leg").value)
        self.slow_factor = float(self.get_parameter("slow_factor").value)
        self.pos = {}
        self.cmd = {}
        self.sub = self.create_subscription(
            comms.output.motor_command.type,
            comms.output.motor_command.name,
            self.on_cmd,
            comms.output.motor_command.qos,
        )
        self.pub = self.create_publisher(
            comms.input.motor_sensor.type,
            comms.input.motor_sensor.name,
            comms.input.motor_sensor.qos,
        )
        self.timer = self.create_timer(1.0 / self.rate, self.step)
        self.get_logger().info(
            f"rate-limited sim: max_speed={self.max_speed} rad/s, "
            f"leg {self.slow_leg} slowed x{self.slow_factor:.3f}"
        )

    def speed_of(self, name: str) -> float:
        if name.startswith(f"joint{self.slow_leg}_"):
            return self.max_speed * self.slow_factor
        return self.max_speed

    def on_cmd(self, msg: JointState):
        for i, name in enumerate(msg.name):
            if name not in self.pos:
                self.pos[name] = 0.0
                self.cmd[name] = 0.0
            if len(msg.position) > i and np.isfinite(msg.position[i]):
                self.cmd[name] = float(msg.position[i])

    def step(self):
        if not self.pos:
            return
        dt = 1.0 / self.rate
        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        for name, p in self.pos.items():
            vmax = self.speed_of(name) * dt
            p += float(np.clip(self.cmd[name] - p, -vmax, vmax))
            self.pos[name] = p
            out.name.append(name)
            out.position.append(p)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = RateLimitedSim()
    try:
        rclpy.spin(node)
    except Exception:  # SIGINT / external shutdown at teardown
        pass


if __name__ == "__main__":
    main(sys.argv)
