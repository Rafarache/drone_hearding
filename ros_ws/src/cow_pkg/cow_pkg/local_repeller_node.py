"""Improved controller; original PeopleRepeller remains independently usable."""
import math
from pathlib import Path
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from .repeller_node import PeopleRepeller
from .local_behavior import CowState, commands, load_local_config


class LocalRepeller(PeopleRepeller):
    def __init__(self):
        super().__init__()
        path = self.declare_parameter('local_config_file', '').value
        self.local_config = load_local_config(path or Path(get_package_share_directory('cow_pkg')) / 'config/local_behavior.xml')
        if self.local_config.drone_radius <= self.drone_approach_radius + self.push_point_margin:
            raise ValueError('Local drone radius must exceed the pushing distance')
        self.states = {}
        self.previous = {}
        self.drone_times = {}
        self.last_diagnostic = -math.inf
        self.last_update = None
        self.state_time = None
        self.get_logger().info('Cow behavior: local_interactions; full_speed_force=1; short-range separation and swept-body clearance')

    def models_callback(self, msg):
        states = {}
        for i, name in enumerate(msg.name):
            if name not in self.publishers_dict or i >= len(msg.pose):
                continue
            p = msg.pose[i]
            q = p.orientation
            if not all(math.isfinite(v) for v in (p.position.x, p.position.y, q.x, q.y, q.z, q.w)):
                continue
            twist = msg.twist[i] if i < len(msg.twist) else Twist()
            values = (twist.linear.x, twist.linear.y, twist.angular.z)
            if not all(math.isfinite(v) for v in values):
                continue
            states[name] = CowState(p.position.x, p.position.y, self.quaternion_to_yaw(q), *values)
        self.states = states
        self.state_time = self.get_clock().now().nanoseconds/1e9

    def drone_callback(self, msg, namespace):
        if all(math.isfinite(v) for v in (msg.position.x, msg.position.y)):
            self.drone_pos_dir[namespace] = msg
            self.drone_times[namespace] = self.get_clock().now().nanoseconds/1e9
        else:
            self.drone_pos_dir.pop(namespace, None)
            self.drone_times.pop(namespace, None)

    def move_cows(self):
        now = self.get_clock().now().nanoseconds/1e9
        if self.stopped:
            self.previous.clear()
            self.stop(None)
            return
        dt = self.config.control_period_seconds if self.last_update is None else now-self.last_update
        self.last_update = now
        if dt <= 0:
            self.previous.clear()
        states = self.states if self.state_time is not None and 0 <= now-self.state_time <= 1 else {}
        drones = [(p.position.x, p.position.y) for name, p in self.drone_pos_dir.items()
                  if 0 <= now-self.drone_times.get(name, -math.inf) <= 1]
        diagnostics = {} if now-self.last_diagnostic >= 5 else None
        result = commands(states, drones, self.config, self.local_config, self.previous, dt,
                          diagnostics, fence=self.fence)
        if diagnostics is not None:
            self.last_diagnostic = now
            for name, detail in diagnostics.items():
                if detail['force'] > self.config.force_stop_threshold and detail['requested'] != detail['command']:
                    self.get_logger().info(
                        f"Cow clearance: {name} force={detail['force']:.3f} gap={detail['gap']:.3f} m "
                        f"requested=({detail['requested'][0]:.3f},{detail['requested'][1]:.3f}) "
                        f"command=({detail['command'][0]:.3f},{detail['command'][1]:.3f})")
        for name, publisher in self.publishers_dict.items():
            message = Twist()
            message.linear.x, message.angular.z = result.get(name, (0., 0.))
            publisher.publish(message)
        self.previous = result


def main(args=None):
    rclpy.init(args=args)
    node = LocalRepeller()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
