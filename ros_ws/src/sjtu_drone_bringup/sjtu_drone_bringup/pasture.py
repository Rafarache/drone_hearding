"""Build the Gazebo pasture fence from the scenario rectangle."""

import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET


# Keep the original 4.0 x 0.24 x 1.5 panel proportions at a height that
# clears the drone's roughly 0.9 m cruise altitude.
FENCE_HEIGHT_M = 0.60
PANEL_LENGTH_M = FENCE_HEIGHT_M * (4.0 / 1.5)
FENCE_THICKNESS_M = FENCE_HEIGHT_M * (0.24 / 1.5)
DRONE_PADDING_M = 4.0


def fence_sdf(bounds, mesh_path):
    """Use an X-aligned, ground-level mesh with unit length, width and height."""
    min_x, max_x, min_y, max_y = bounds
    width, height = max_x - min_x, max_y - min_y
    center_x, center_y = (min_x + max_x) / 2, (min_y + max_y) / 2
    mesh_uri = Path(mesh_path).resolve().as_uri()
    root = ET.Element('sdf', version='1.6')
    model = ET.SubElement(root, 'model', name='pasture_fence')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='border')
    sides = (
        ('south', center_x, min_y, width, 0.0),
        ('north', center_x, max_y, width, 0.0),
        ('west', min_x, center_y, height, math.pi / 2),
        ('east', max_x, center_y, height, math.pi / 2),
    )
    for name, x, y, length, yaw in sides:
        collision = ET.SubElement(link, 'collision', name=name)
        ET.SubElement(collision, 'pose').text = f'{x} {y} {FENCE_HEIGHT_M / 2} 0 0 {yaw}'
        box = ET.SubElement(ET.SubElement(collision, 'geometry'), 'box')
        ET.SubElement(box, 'size').text = (
            f'{length + FENCE_THICKNESS_M} {FENCE_THICKNESS_M} {FENCE_HEIGHT_M}')

        count = max(1, math.floor(length / PANEL_LENGTH_M + 0.5))
        panel_length = length / count
        for index in range(count):
            offset = -length / 2 + (index + 0.5) * panel_length
            panel_x = x + offset * math.cos(yaw)
            panel_y = y + offset * math.sin(yaw)
            visual = ET.SubElement(link, 'visual', name=f'{name}_{index}')
            ET.SubElement(visual, 'pose').text = f'{panel_x} {panel_y} 0 0 0 {yaw}'
            mesh = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
            ET.SubElement(mesh, 'uri').text = mesh_uri
            ET.SubElement(mesh, 'scale').text = (
                f'{panel_length} {FENCE_THICKNESS_M} {FENCE_HEIGHT_M}')
    return ET.tostring(root, encoding='unicode')


def spawn_main():
    import rclpy
    from gazebo_msgs.srv import SpawnEntity
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    rclpy.init()
    node = rclpy.create_node('spawn_pasture_fence')
    try:
        bounds = node.declare_parameter('pasture_bounds', [0.0] * 4).value
        mesh_path = Path(node.declare_parameter('fence_mesh', '').value)
        if not mesh_path.is_file():
            raise RuntimeError(f'Fence mesh is missing: {mesh_path}')
        client = node.create_client(SpawnEntity, '/spawn_entity')
        if not client.wait_for_service(timeout_sec=30.0):
            raise RuntimeError('Timed out waiting for Gazebo /spawn_entity')

        # The factory advertises its service before Gazebo restores the world's
        # saved time. Spawning during that jump can expire a queued insertion.
        stamps = []

        def clock_changed(message):
            stamps.append(message.clock.sec * 1_000_000_000 + message.clock.nanosec)

        subscription = node.create_subscription(Clock, '/clock', clock_changed,
                                                qos_profile_sensor_data)
        deadline = time.monotonic() + 30.0
        while len(stamps) < 2 or not 0 < stamps[-2] < stamps[-1]:
            if time.monotonic() >= deadline:
                raise RuntimeError('Timed out waiting for Gazebo simulation time to advance')
            rclpy.spin_once(node, timeout_sec=0.2)
        node.destroy_subscription(subscription)

        request = SpawnEntity.Request()
        request.name = 'pasture_fence'
        request.xml = fence_sdf(bounds, mesh_path)
        request.initial_pose.orientation.w = 1.0
        result = client.call_async(request)
        rclpy.spin_until_future_complete(node, result, timeout_sec=30.0)
        if not result.done():
            raise RuntimeError('Timed out spawning pasture fence')
        response = result.result()
        if not response.success:
            raise RuntimeError(f'Gazebo could not spawn pasture fence: {response.status_message}')
        node.get_logger().info('Spawned pasture fence')
    except Exception as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
