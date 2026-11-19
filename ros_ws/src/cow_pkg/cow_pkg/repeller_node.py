import math

import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Pose, Twist
from std_msgs.msg import Empty
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.node import Node

from cow_pkg.config import load_cow_config
from cow_pkg.fence import Fence, MODEL_RADIUS_M
from cow_pkg.interaction import cow_interaction_vector
from cow_pkg.motion import force_to_velocity


class PeopleRepeller(Node):
    def __init__(self):
        super().__init__('cow_repeller')

        self.stopped = False
        self.stop_subscription = self.create_subscription(
            Empty, '/simulation/stop', self.stop,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.config = load_cow_config(
            self.declare_parameter('config_file', '').value or None)
        bounds = self.declare_parameter('pasture_bounds', [0.0] * 4).value
        thickness = self.declare_parameter('fence_half_thickness', 0.0).value
        self.fence = Fence(bounds, thickness) if any(bounds) else None
        self.drone_namespace_prefix = str(
            self.declare_parameter('drone_namespace_prefix', '').value
        )
        self.cow_name_prefix = str(
            self.declare_parameter('cow_name_prefix', '').value
        )
        self.number_of_drones = int(
            self.declare_parameter('number_of_drones', 0).value
        )
        self.number_of_cows = int(
            self.declare_parameter('number_of_cows', 0).value
        )
        self.drone_approach_radius = float(
            self.declare_parameter('drone_approach_radius', -1.0).value
        )
        self.push_point_margin = float(
            self.declare_parameter('push_point_margin', -1.0).value
        )
        self._validate_shared_parameters()

        self.drone_sub_list = {}
        self.drone_pos_dir = {}
        for index in range(self.number_of_drones):
            name = self.drone_namespace_prefix + str(index)
            self.drone_sub_list[name] = self.create_subscription(
                Pose,
                name + '/gt_pose',
                lambda msg, n=name: self.drone_callback(msg, n),
                10,
            )

        self.position_sub = self.create_subscription(
            ModelStates,
            '/gazebo/model_states',
            self.models_callback,
            10,
        )

        self.cows_dict = None
        self.cow_yaw_rates = {}
        self.cow_speeds = {}

        minimum_sensing_radius = (
            self.drone_approach_radius + self.push_point_margin
        )
        if self.config.drone_sensing_radius_m <= minimum_sensing_radius:
            raise ValueError(
                'cow_config.xml drone_sensing_radius_m must be greater than '
                'the shared drone approach radius plus push-point margin'
            )

        self.publishers_dict = {}
        for index in range(self.number_of_cows):
            cow_key = self.cow_name_prefix + str(index)
            self.publishers_dict[cow_key] = self.create_publisher(
                Twist,
                f'/{cow_key}/cmd_vel',
                10,
            )

        self.timer = self.create_timer(
            self.config.control_period_seconds,
            self.move_cows,
        )

        self.get_logger().info(
            f'Loaded cow configuration: {self.config.source_path}; '
            f'drones={self.number_of_drones}, cows={self.number_of_cows}, '
            f'drone sensing={self.config.drone_sensing_radius_m:.2f} m, '
            f'cow equilibrium={self.config.cow_equilibrium_distance_m:.2f} m, '
            f'cow cutoff={self.config.cow_cutoff_distance_m:.2f} m, '
            f'approach={minimum_sensing_radius:.2f} m, '
            f'force updates={1.0 / self.config.control_period_seconds:.1f} Hz'
        )
        self.get_logger().info(
            f'Cow steering: stop force={self.config.force_stop_threshold:g}, '
            f'heading tolerance={self.config.heading_tolerance_rad:.3f} rad, '
            f'P={self.config.heading_proportional_gain:g}, '
            f'angular-rate damping={self.config.heading_derivative_gain:g}'
        )

    def _validate_shared_parameters(self):
        if not self.drone_namespace_prefix:
            raise ValueError('drone_namespace_prefix cannot be empty')
        if not self.cow_name_prefix:
            raise ValueError('cow_name_prefix cannot be empty')
        if self.number_of_drones < 1:
            raise ValueError('number_of_drones must be at least one')
        if self.number_of_cows < 1:
            raise ValueError('number_of_cows must be at least one')
        if (
            not math.isfinite(self.drone_approach_radius)
            or self.drone_approach_radius <= 0.0
        ):
            raise ValueError('drone_approach_radius must be positive')
        if (
            not math.isfinite(self.push_point_margin)
            or self.push_point_margin < 0.0
        ):
            raise ValueError('push_point_margin must be nonnegative')

    @staticmethod
    def quaternion_to_yaw(orientation):
        siny_cosp = 2.0 * (
            orientation.w * orientation.z
            + orientation.x * orientation.y
        )
        cosy_cosp = 1.0 - 2.0 * (
            orientation.y * orientation.y
            + orientation.z * orientation.z
        )
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def normalize_rad_neg_pi_to_pi(angle_rad):
        return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi

    def stop(self, _msg):
        self.stopped = True
        for publisher in self.publishers_dict.values():
            publisher.publish(Twist())

    def move_cows(self):
        if self.stopped:
            self.stop(None)
            return
        if self.cows_dict is None or not self.publishers_dict:
            return

        for key, publisher in self.publishers_dict.items():
            value = self.cows_dict.get(key)
            if value is None:
                publisher.publish(Twist())
                continue

            px = value.position.x
            py = value.position.y
            force_x = 0.0
            force_y = 0.0

            for drone_pose in self.drone_pos_dir.values():
                if drone_pose is None:
                    continue
                delta_x = px - drone_pose.position.x
                delta_y = py - drone_pose.position.y
                distance = math.hypot(delta_x, delta_y)
                if (
                    0.0
                    < distance
                    <= self.config.drone_sensing_radius_m
                ):
                    magnitude = 1.0 / (distance * distance)
                    force_x += magnitude * delta_x / distance
                    force_y += magnitude * delta_y / distance

            for other_key, other_pose in self.cows_dict.items():
                if other_key == key or other_pose is None:
                    continue
                # The signed curve uses the direction toward the other cow:
                # negative pushes away, positive pulls toward it.
                cow_force_x, cow_force_y = cow_interaction_vector(
                    other_pose.position.x - px,
                    other_pose.position.y - py,
                    self.config,
                )
                force_x += cow_force_x
                force_y += cow_force_y

            yaw = self.quaternion_to_yaw(value.orientation)
            if self.fence:
                dt, braking = self.config.control_period_seconds, 0.5
                force_x, force_y = self.fence.steer(
                    key, px, py, MODEL_RADIUS_M, force_x, force_y,
                    self.config.full_speed_force, self.cow_speeds.get(key, 0.0), dt, braking)
            twist = Twist()
            twist.linear.x, twist.angular.z = force_to_velocity(
                force_x, force_y, yaw, self.config,
                yaw_rate=self.cow_yaw_rates.get(key, 0.0),
            )
            if self.fence:
                for scale in (1.0, 0.5, 0.0):
                    candidate = twist.linear.x * scale, twist.angular.z
                    if self.fence.permits(px, py, yaw, MODEL_RADIUS_M, candidate, dt, braking):
                        twist.linear.x = candidate[0]
                        break
            publisher.publish(twist)

    def drone_callback(self, msg, namespace):
        self.drone_pos_dir[namespace] = msg

    def models_callback(self, msg):
        dictionary = {}
        yaw_rates = {}
        speeds = {}

        for index, name in enumerate(msg.name):
            if name not in self.publishers_dict or index >= len(msg.pose):
                continue
            if not all(math.isfinite(value) for value in
                       (msg.pose[index].position.x, msg.pose[index].position.y)):
                continue
            dictionary[name] = msg.pose[index]
            yaw_rates[name] = msg.twist[index].angular.z if index < len(msg.twist) else 0.0
            if index < len(msg.twist):
                velocity = msg.twist[index].linear
                speeds[name] = math.hypot(velocity.x, velocity.y)

        self.cows_dict = dictionary
        self.cow_yaw_rates = yaw_rates
        self.cow_speeds = speeds


def main(args=None):
    rclpy.init(args=args)
    node = PeopleRepeller()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
