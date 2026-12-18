import rclpy
from rclpy.node import Node

from lab4_interfaces.srv import MoveToPose

# Look move_arm_server.py

def main(args=None):
    rclpy.init(args=args)

    node = Node("move_arm_client")

    # Target pose of the end effector (arm_tool_link) w.r.t. base_link
    position = [0.4, 0.4, 0.8]
    quat_xyzw = [1.0, 0.0, 0.0, 0.0]
    cartesian = False

    # TODO (slide "Exercise - Part 2"):
    #  1. create the client: node.create_client(MoveToPose, "move_to_pose"), and wait
    #     for the server: while not client.wait_for_service(timeout_sec=1.0): log and retry
    client = node.create_client(MoveToPose, "move_to_pose")
    while not client.wait_for_service(timeout_sec=1.0):
        node.get_logger().info("Waiting for service /move_to_pose...")

    #  2. create the request (MoveToPose.Request()) and fill request.target.position,
    #     request.target.orientation and request.cartesian with the values above
    request = MoveToPose.Request()
    request.target.position.x = position[0]
    request.target.position.y = position[1]
    request.target.position.z = position[2]
    request.target.orientation.x = quat_xyzw[0]
    request.target.orientation.y = quat_xyzw[1]
    request.target.orientation.z = quat_xyzw[2]
    request.target.orientation.w = quat_xyzw[3]
    request.cartesian = cartesian

    #  3. call the service with client.call_async(request), and wait for the response
    #     with rclpy.spin_until_future_complete(node, future)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future)

    #  4. get the response (future.result()) and log success and message
    response = future.result()
    if response is not None and response.success:
        node.get_logger().info(f"Success: {response.message}")
    else:
        node.get_logger().error(f"Failure: {response.message if response is not None else 'no response'}")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
