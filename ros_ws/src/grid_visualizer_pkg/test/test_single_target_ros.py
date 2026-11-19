"""Controlled navigation scenarios verify one attraction and target replacement."""
from pathlib import Path
import json
import math
import re
import subprocess
import time
import xml.etree.ElementTree as ET

import pytest
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point32, PolygonStamped, Pose, PoseArray
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String


def pose(x, y):
    value = Pose()
    value.position.x, value.position.y = float(x), float(y)
    value.orientation.w = 1.
    return value


@pytest.mark.parametrize('total_drones', [1, 2])
def test_single_target_search_cows_and_hold(tmp_path, total_drones):
    rclpy.init()
    driver = Node('single_target_driver')
    executor = SingleThreadedExecutor()
    executor.add_node(driver)
    executable = str(Path(get_package_prefix('grid_visualizer_pkg')) /
                     'lib/grid_visualizer_pkg/grid_visualizer_node')
    log = tmp_path / 'selector.log'
    parameters = dict(drone_index=0, total_drones=total_drones,
                      global_map_center_x=0., global_map_center_y=0.,
                      global_map_width=40., global_map_height=40.,
                      drone_namespace_prefix='/single_target_drone',
                      cow_positions_topic='/single_target_cows',
                      cow_exclusion_radius=2., push_point_margin=2.,
                      goal_x=0., goal_y=0., goal_radius=3.,
                      final_goal_reached_radius=5., use_sim_time=True,
                      show_vector_grid=False, show_occupancy_grid=False,
                      show_coverage_map=False)
    if total_drones == 2:
        # Frozen configurations created before the selector omit its new settings.
        tree = ET.parse(Path(__file__).parents[1] / 'config/grid_config.xml')
        root = tree.getroot()
        for element in list(root):
            if element.tag.startswith(('cow_goal_bonus_', 'cow_group_', 'cow_search_penalty_')) or element.tag == 'target_switch_margin':
                root.remove(element)
        legacy = tmp_path / 'legacy.xml'
        tree.write(legacy, encoding='utf-8', xml_declaration=True)
        parameters['config_file'] = str(legacy)
    args = [executable, '--ros-args', '-r', '__node:=single_target_grid']
    for key, value in parameters.items():
        args += ['-p', f'{key}:={str(value).lower() if isinstance(value, bool) else value}']
    output = log.open('w')
    process = subprocess.Popen(args, stdout=output, stderr=subprocess.STDOUT)
    try:
        positions = driver.create_publisher(Pose, '/single_target_drone0/gt_pose', 10)
        peers = driver.create_publisher(Pose, '/single_target_drone1/gt_pose', 10)
        cows = driver.create_publisher(PoseArray, '/single_target_cows', 10)
        observations = driver.create_publisher(PolygonStamped, '/single_target_drone0/processed_view', 10)
        clocks = driver.create_publisher(Clock, '/clock', 10)
        goals, commands, states, focuses = [], [], [], []
        driver.create_subscription(String, '/single_target_drone0/search_state',
                                   lambda msg: (goals.append(json.loads(msg.data)['goal']), states.append(json.loads(msg.data))), 10)
        driver.create_subscription(Pose, '/single_target_drone0/focusin', focuses.append, 10)
        driver.create_subscription(Pose, '/single_target_drone0/goto', commands.append, 10)
        elapsed = 0.
        def pump(cow_positions, fully_seen=False, duration=2.):
            nonlocal elapsed
            start = len(log.read_text())
            deadline = time.monotonic() + duration
            while time.monotonic() < deadline:
                elapsed += .15
                stamp = Clock()
                stamp.clock.sec = 100 + int(elapsed)
                stamp.clock.nanosec = int((elapsed % 1) * 1e9)
                clocks.publish(stamp)
                own_pose = pose(6, 4)
                if total_drones == 2:
                    # Complete the existing startup turn away from the peer.
                    yaw = math.atan2(14, 16)
                    own_pose.orientation.z = math.sin(yaw/2)
                    own_pose.orientation.w = math.cos(yaw/2)
                positions.publish(own_pose)
                if total_drones == 2:
                    peers.publish(pose(-10, -10))
                cows.publish(PoseArray(poses=[pose(*p) for p in cow_positions]))
                polygon = PolygonStamped()
                polygon.header.frame_id = 'map'
                corners = [(-20., -20.), (20., -20.), (20., 20.), (-20., 20.)] if fully_seen else [
                    (5., 3.), (6., 3.), (6., 4.), (5., 4.)]
                polygon.polygon.points = [Point32(x=x, y=y, z=0.) for x, y in corners]
                observations.publish(polygon)
                executor.spin_once(timeout_sec=.02)
                time.sleep(.01)
            assert process.poll() is None, log.read_text()
            return log.read_text()[start:]

        # Searching and several opposing cow candidates coexist, with one sink.
        pump([(4, 0), (-8, 0)], duration=3.)
        text = log.read_text()
        active = re.findall(r'active=(\d+)', text)
        assert active and set(active) == {'1'}, text
        assert 'target switched:' in text
        multipliers = [float(value) for value in re.findall(r'proximity_multiplier=([\d.]+)', text)]
        assert multipliers and any(value < 1 for value in multipliers), text
        navigation = states[-1]['navigation']
        assert navigation['search'] is not None and navigation['cow'] is not None
        if navigation['active'] == 'search':
            assert focuses
            assert focuses[-1].position.x == pytest.approx(navigation['search']['patch_center'][0])
            assert focuses[-1].position.y == pytest.approx(navigation['search']['patch_center'][1])
        assert commands
        assert all(abs(c.position.x-6) <= .50001 and abs(c.position.y-4) <= .50001 for c in commands)
        # Coverage completion must immediately leave one cow attraction.
        pump([(4, 0), (-8, 0)], fully_seen=True)
        assert 'target switched: Cow' in log.read_text()
        assert goals and goals[-1] is None
        assert 'proximity_multiplier=1.0000' in log.read_text()
        assert 'search_distance_m=none' in log.read_text()
        # Removing a selected cow chooses the remaining candidate.
        pump([(4, 0)], fully_seen=True)
        assert 'Cow (8.00,0.00)' in log.read_text()
        assert states[-1]['navigation']['active'] == 'cow'
        assert states[-1]['navigation']['cow']['position'] == [8, 0]
        assert focuses[-1].position.x == pytest.approx(4)
        assert focuses[-1].position.y == pytest.approx(0)
        # The final command approaches the selected cow push point (8,0).
        assert 2*(commands[-1].position.x-6)-4*(commands[-1].position.y-4) > 0
        # With neither type of target, publish a bounded hold.
        tail = pump([], fully_seen=True)
        assert 'active=0' in tail and 'target cleared:' in tail
        assert abs(commands[-1].position.x-6) < 1e-6
        assert abs(commands[-1].position.y-4) < 1e-6
    finally:
        process.terminate()
        process.wait(timeout=5)
        output.close()
        executor.remove_node(driver)
        driver.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
