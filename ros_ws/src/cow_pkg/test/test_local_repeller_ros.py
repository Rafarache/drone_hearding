"""Exercise the improved controller's ROS bridge and stop latch."""
import time
from geometry_msgs.msg import Pose, Twist
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import Empty
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from cow_pkg.local_repeller_node import LocalRepeller


def test_local_ros_pressure_wait_resume_and_stop():
    rclpy.init(args=['--ros-args', '-p', 'number_of_cows:=2', '-p', 'number_of_drones:=1',
                     '-p', 'cow_name_prefix:=local_cow', '-p', 'drone_namespace_prefix:=/local_drone',
                     '-p', 'drone_approach_radius:=2.0', '-p', 'push_point_margin:=2.0'])
    driver, repeller = Node('local_test_driver'), LocalRepeller()
    executor = SingleThreadedExecutor()
    executor.add_node(driver)
    executor.add_node(repeller)
    received = []
    sub = driver.create_subscription(Twist, '/local_cow0/cmd_vel', received.append, 10)
    models = driver.create_publisher(ModelStates, '/gazebo/model_states', 10)
    drone = driver.create_publisher(Pose, '/local_drone0/gt_pose', 10)
    stopper = driver.create_publisher(Empty, '/simulation/stop', QoSProfile(depth=1,
        reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def pose(x):
        result = Pose()
        result.position.x = float(x)
        result.orientation.w = 1.
        return result
    def pump(other, duration=1.2):
        deadline = time.monotonic()+duration
        while time.monotonic() < deadline:
            models.publish(ModelStates(name=['local_cow1', 'local_cow0'],
                pose=[pose(other), pose(0)], twist=[Twist(), Twist()]))
            drone.publish(pose(-4))
            executor.spin_once(timeout_sec=.01)
    try:
        pump(30)
        assert received and abs(received[-1].linear.x-.3) < .001
        pump(2.03)
        assert received[-1].linear.x < .001
        pump(30)
        assert received[-1].linear.x > .29
        stopper.publish(Empty())
        pump(30, .6)
        assert repeller.stopped and received[-1] == Twist()
        assert sub
    finally:
        executor.remove_node(driver)
        executor.remove_node(repeller)
        driver.destroy_node()
        repeller.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
