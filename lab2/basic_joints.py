from threading import Thread
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from pymoveit2 import MoveIt2

## Gazebo - Moveit - node basic_joints

##############################
# Tiago Parameters

JOINT_NAMES = [
    "torso_lift_joint",
    "arm_1_joint",
    "arm_2_joint",
    "arm_3_joint",
    "arm_4_joint",
    "arm_5_joint",
    "arm_6_joint",
    "arm_7_joint",
    "arm_tool_joint",
]

BASE_LINK_NAME = "base_link"

END_EFFECTOR_NAME = "arm_tool_link"

GROUP_NAME = "arm_torso"

##############################


def main():
    rclpy.init()

    # Create node for this example
    node = Node("example_tiago_joints")
    
    # Target joint configuration: one value per MOVABLE joint of the
    # arm_torso group, in the same order as JOINT_NAMES
    # (torso_lift_joint [m], arm_1_joint ... arm_7_joint [rad]).
    # arm_tool_joint is a fixed joint, so there are 8 values, not 9.
    joint_positions = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    # TODO (slide "Pose Goal", 2nd page) - same as in basic_pose.py:
    #  - create a ReentrantCallbackGroup    callback_group = ReentrantCallbackGroup()
    callback_group = ReentrantCallbackGroup()
    #  - create the MoveIt2 interface using the Tiago parameters defined above
    moveit2 = MoveIt2(
        node=node,
        joint_names=JOINT_NAMES,
        base_link_name=BASE_LINK_NAME,
        end_effector_name=END_EFFECTOR_NAME,
        group_name=GROUP_NAME,
        callback_group=callback_group,
    )
    #  - set the planner: moveit2.planner_id = "RRTConnectkConfigDefault"
    moveit2.planner_id = "RRTConnectkConfigDefault"

    # TODO (slide "Pose Goal", 3rd page) - same as in basic_pose.py:
    #  - spin the node in a background thread with a MultiThreadedExecutor(2);
    #    store the thread in a variable called executor_thread
    executor = rclpy.executors.MultiThreadedExecutor(2)
    executor.add_node(node)
    executor_thread = Thread(target=executor.spin, daemon=True, args=())
    executor_thread.start()
    #  - wait a bit for initialization: node.create_rate(1.0).sleep()
    node.create_rate(1.0).sleep()

    # TODO (optional): scale velocity and acceleration of the joints, e.g.
    moveit2.max_velocity = 1.0
    moveit2.max_acceleration = 1.0

    # TODO (slide "Joint Goal"):
    #  - log the target joint positions with node.get_logger().info(...)
    node.get_logger().info(f"Moving to joints: {list(joint_positions)}")
    #  - move to the joint configuration with moveit2.move_to_configuration(...)
    moveit2.move_to_configuration(joint_positions)
    #  - wait for the motion to finish with moveit2.wait_until_executed()
    moveit2.wait_until_executed()
    #  - then try other configurations (respect the joint limits!)
    node.get_logger().info("Done Joints!")

    rclpy.shutdown()
    # TODO: join the executor thread here (executor_thread.join())
    executor_thread.join()
    exit(0)


if __name__ == "__main__":
    main()
