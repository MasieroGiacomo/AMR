import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node

from lab5_interfaces.action import MoveToPose

# See move_arm_action_sever,py

def main(args=None):
    rclpy.init(args=args)

    node = Node("move_arm_action_client")

    # Target pose of the end effector (arm_tool_link) w.r.t. base_link
    #position = [0.5, 0.0, 1.0]
    position = [0.4, -0.4, 0.8]
    quat_xyzw = [1.0, 0.0, 0.0, 0.0]
    cartesian = False

    # > 0: cancel the goal if it is not finished after this time [s]
    cancel_after = 0.0

    # TODO (slide "Exercise: Client Node"):
    #  1. create the client: ActionClient(node, MoveToPose, "move_to_pose"), and wait
    #     for the server: while not client.wait_for_server(timeout_sec=1.0): log and retry
    client = ActionClient(node, MoveToPose, "move_to_pose")
    while not client.wait_for_server(timeout_sec=1.0):
        node.get_logger().info("Waiting for action server /move_to_pose...")

    #  2. create the goal (MoveToPose.Goal()) and fill goal.target.position,
    #     goal.target.orientation and goal.cartesian with the values above
    goal = MoveToPose.Goal()
    goal.target.position.x = position[0]
    goal.target.position.y = position[1]
    goal.target.position.z = position[2]
    goal.target.orientation.x = quat_xyzw[0]
    goal.target.orientation.y = quat_xyzw[1]
    goal.target.orientation.z = quat_xyzw[2]
    goal.target.orientation.w = quat_xyzw[3]
    goal.cartesian = cartesian

    #  3. send the goal with client.send_goal_async(goal, feedback_callback=feedback_callback),
    #     and wait until it is accepted or rejected with rclpy.spin_until_future_complete()
    #### define the feedback_callback function, otherwise nothing will happen when the server publishes feedback
    def feedback_callback(feedback_msg):
        feedback = feedback_msg.feedback
        node.get_logger().info(f"[{feedback.state}] distance to target: {feedback.distance:.3f} m")
    # Send the goal, and wait until the server accepts or rejects it
    send_goal_future = client.send_goal_async(goal, feedback_callback=feedback_callback)
    rclpy.spin_until_future_complete(node, send_goal_future)
    
    #  4. goal_handle = send_goal_future.result(): if not goal_handle.accepted, log an error,
    #     destroy the node, shut down and return
    goal_handle = send_goal_future.result()
    if not goal_handle.accepted:
        node.get_logger().error("Goal rejected")
        node.destroy_node()
        rclpy.shutdown()
        return

    #  5. result_future = goal_handle.get_result_async()
    #     - if cancel_after > 0.0: spin until result_future is complete with
    #       timeout_sec=cancel_after; if it is still not done(), log, call
    #       goal_handle.cancel_goal_async() and spin until that future is complete
    #     - spin until result_future is complete
    node.get_logger().info("Goal accepted")

    # Wait for the result: feedback_callback is called in the meantime
    result_future = goal_handle.get_result_async()

    if cancel_after > 0.0:
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=cancel_after)
        if not result_future.done():
            node.get_logger().warn("Canceling the goal...")
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel_future)
            if len(cancel_future.result().goals_canceling) == 0:
                node.get_logger().warn("Cancel request rejected")

    rclpy.spin_until_future_complete(node, result_future)

    #  6. log the result (result_future.result().result: success and message) according to
    #     the final status (result_future.result().status): GoalStatus.STATUS_SUCCEEDED,
    #     GoalStatus.STATUS_CANCELED, or else aborted
    status = result_future.result().status
    result = result_future.result().result

    if status == GoalStatus.STATUS_SUCCEEDED:
        node.get_logger().info(f"Succeeded: {result.message}")
    elif status == GoalStatus.STATUS_CANCELED:
        node.get_logger().warn(f"Canceled: {result.message}")
    else:
        node.get_logger().error(f"Aborted: {result.message}")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
