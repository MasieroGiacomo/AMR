import math

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

# Gazebo (moveit:=false) - Nav2 - node initial_pose_publisher - move with action send_goal -
# - move with client navigate_to_pose_client

# ros2 launch lab6 navigation.launch.py map_path:=/home/jack/tiago_ws/maps/my_map rviz:=True

# ros2 run lab6 initial_pose_publisher --ros-args -p x:=1.5 -p y:=-2.2 -p yaw:=-90.0

# ros2 action send_goal --feedback /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: -1.5}, orientation: {w: 1.0}}}}"

# ros2 run lab6 navigate_to_pose_client --ros-args -p x:=1.0 -p y:=-1.5 -p yaw:=90.0

def navigate_to_pose(node, client, x, y, yaw_deg, cancel_after=0.0):
    """Send the robot to (x, y, yaw) in the map frame and wait: return the final status of the goal."""
    # TODO (slides "Part 3: the NavigateToPose Action" and "Exercise: navigate_to_pose_client"):
    #  1. create the goal: NavigateToPose.Goal(), and fill goal.pose (a PoseStamped):
    #     header.frame_id "map", header.stamp node.get_clock().now().to_msg(),
    #     pose.position (x, y), pose.orientation: z = sin(yaw / 2), w = cos(yaw / 2) (yaw in rad)
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    goal.pose.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2.0)
    goal.pose.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2.0)

    # Called at every feedback: log it at most once per second
    def feedback_callback(feedback_msg):
        feedback = feedback_msg.feedback
        node.get_logger().info(
            f"distance remaining: {feedback.distance_remaining:.2f} m, "
            f"time: {feedback.navigation_time.sec} s, recoveries: {feedback.number_of_recoveries}",
            throttle_duration_sec=1.0,
        )

    node.get_logger().info(f"Goal: x={x:.2f} m, y={y:.2f} m, yaw={yaw_deg:.1f} deg")

    #  2. send it as in Lab 5: client.send_goal_async(goal, feedback_callback=feedback_callback),
    #     and wait for the goal handle with rclpy.spin_until_future_complete(node, ..., timeout_sec=5.0).
    #     If the future is not done after 5 s the response got lost: send the goal again
    goal_handle = None
    for attempt in range(3):
        send_goal_future = client.send_goal_async(goal, feedback_callback=feedback_callback)
        rclpy.spin_until_future_complete(node, send_goal_future, timeout_sec=5.0)
        if send_goal_future.done():
            goal_handle = send_goal_future.result()
            break
        node.get_logger().warn("No response from the action server: sending the goal again")
    #  3. if the goal is not accepted: log an error and return GoalStatus.STATUS_ABORTED
    if goal_handle is None or not goal_handle.accepted:
        node.get_logger().error("Goal rejected")
        return GoalStatus.STATUS_ABORTED

    #  4. result_future = goal_handle.get_result_async()
    #     - if cancel_after > 0.0: wait for it with timeout_sec=cancel_after; if it is still
    #       not done, log and cancel with goal_handle.cancel_goal_async() (wait for that future)
    #     - wait until result_future is complete
    result_future = goal_handle.get_result_async()

    if cancel_after > 0.0:
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=cancel_after)
        if not result_future.done():
            node.get_logger().warn("Canceling the goal...")
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel_future)

    rclpy.spin_until_future_complete(node, result_future)

    #  5. the result of NavigateToPose is empty: status = result_future.result().status
    #     log it (GoalStatus.STATUS_SUCCEEDED, STATUS_CANCELED, else aborted) and return it
    status = result_future.result().status
    if status == GoalStatus.STATUS_SUCCEEDED:
        node.get_logger().info("Goal reached")
    elif status == GoalStatus.STATUS_CANCELED:
        node.get_logger().warn("Goal canceled")
    else:
        node.get_logger().error("Goal failed (aborted)")

    return status


def main(args=None):
    rclpy.init(args=args)

    # Nav2 runs on the simulation clock (/clock): this node too
    node = Node("navigate_to_pose_client", parameter_overrides=[Parameter("use_sim_time", value=True)])

    # Goal pose of the robot in the map frame: x [m], y [m], yaw [deg]
    # ROS parameters: ros2 run lab6 navigate_to_pose_client --ros-args -p x:=1.0 -p y:=-1.5 -p yaw:=90.0
    x = node.declare_parameter("x", 1.0).value
    y = node.declare_parameter("y", -1.5).value
    yaw_deg = node.declare_parameter("yaw", 90.0).value

    # > 0: cancel the goal if it is not finished after this time [s]
    cancel_after = node.declare_parameter("cancel_after", 0.0).value

    # Nav2 (bt_navigator) is the action server
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    while not client.wait_for_server(timeout_sec=1.0):
        node.get_logger().info("Waiting for action server /navigate_to_pose...")

    navigate_to_pose(node, client, x, y, yaw_deg, cancel_after)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
