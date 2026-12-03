"""Read live planning inputs from each robot in the shared map frame."""

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.srv import GetCostmap
from rclpy.time import Time


def _wait(node, future, timeout_sec, source):
    rclpy.spin_until_future_complete(node, future, executor=node.executor, timeout_sec=timeout_sec)
    if not future.done():
        future.cancel()
        raise TimeoutError(f"Timed out waiting for {source}")
    return future.result()


def read_planning_inputs(node, tf_buffer, goals, *, timeout_sec=5.0):
    """Return {robot_name: (Costmap, current PoseStamped, goal PoseStamped)}.

    Use robot names from the simulation configuration and goals in map metres.
    Call outside executor callbacks with a TF listener on node. This function
    spins the node to receive service replies and TF, up to timeout_sec per wait.
    """
    inputs = {}
    for name, goal in goals.items():
        if goal.header.frame_id != "map":
            raise ValueError(f"{name}: the planning goal must use the map frame")

        service = f"/{name}/global_costmap/get_costmap"
        client = node.create_client(GetCostmap, service)
        try:
            if not client.wait_for_service(timeout_sec=timeout_sec):
                raise TimeoutError(f"Service unavailable: {service}")
            response = _wait(node, client.call_async(GetCostmap.Request()), timeout_sec, service)
        finally:
            node.destroy_client(client)
        if response.map.header.frame_id != "map":
            raise ValueError(f"{service} returned a costmap outside the map frame")

        # Time zero asks TF for the latest pose on this robot's branch.
        base = f"{name}/base_footprint"
        latest = Time()
        _wait(node, tf_buffer.wait_for_transform_async("map", base, latest), timeout_sec, base)
        tf = tf_buffer.lookup_transform("map", base, latest)
        pose = PoseStamped(header=tf.header)
        translation = tf.transform.translation
        pose.pose.position = Point(x=translation.x, y=translation.y, z=translation.z)
        pose.pose.orientation = tf.transform.rotation
        inputs[name] = (response.map, pose, goal)
    return inputs
