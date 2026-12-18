from threading import Thread
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from pymoveit2 import GripperInterface

## Gazebo - Moveit - node basic_gripper

##############################
# Tiago Parameters
JOINT_NAMES = [
    "gripper_left_finger_joint",
    "gripper_right_finger_joint",
]

OPEN_GRIPPER_JOINT_POSITIONS = [0.04, 0.04]

CLOSED_GRIPPER_JOINT_POSITIONS = [0.0, 0.0]

GRIPPER_GROUP_NAME = "gripper"

GRIPPER_COMMAND_ACTION_NAME = "gripper_controller/joint_trajectory"

##############################


def main():
    rclpy.init()

    # Create node for this example
    node = Node("example_tiago_gripper")

    # TODO: create a ReentrantCallbackGroup (as in basic_pose.py)
    callback_group = ReentrantCallbackGroup()

    # TODO (slide "Gripper Goal", 2nd page):
    #  - create the GripperInterface using the Tiago parameters defined above
    #    (gripper_joint_names, open/closed_gripper_joint_positions,
    #     gripper_group_name, callback_group, gripper_command_action_name)
    gripper_interface = GripperInterface(
        node=node,
        gripper_joint_names=JOINT_NAMES,
        open_gripper_joint_positions=OPEN_GRIPPER_JOINT_POSITIONS,
        closed_gripper_joint_positions=CLOSED_GRIPPER_JOINT_POSITIONS,
        gripper_group_name=GRIPPER_GROUP_NAME,
        callback_group=callback_group,
        gripper_command_action_name=GRIPPER_COMMAND_ACTION_NAME,
    )

    # TODO: 
    # - spin the node in a background thread with a MultiThreadedExecutor(2)
    executor = rclpy.executors.MultiThreadedExecutor(2)
    # - store the thread in a variable called executor_thread
    executor.add_node(node)
    executor_thread = Thread(target=executor.spin, daemon=True, args=())
    executor_thread.start()
    #  - wait a bit for initialization: node.create_rate(1.0).sleep()
    node.create_rate(1.0).sleep()

    # TODO (slide "Gripper Goal", 2nd page):
    #  - open the gripper and wait until executed
    node.get_logger().info("Opening gripper")
    gripper_interface.open()
    gripper_interface.wait_until_executed()
    node.get_logger().info("Done Opening gripper")
    #  - close the gripper and wait until executed
    node.get_logger().info("Closing gripper")
    gripper_interface.close()
    gripper_interface.wait_until_executed()
    node.get_logger().info("Done Closing gripper")
    #  - move the fingers to a specific position (e.g. 0.02) and wait until executed
    node.get_logger().info("Moving gripper to position 0.02")
    gripper_interface.move_to_position(0.02)
    gripper_interface.wait_until_executed()
    node.get_logger().info("Done Moving gripper")
    #  - log each step with node.get_logger().info(...)

    rclpy.shutdown()
    # TODO: join the executor thread here (executor_thread.join())
    executor_thread.join()
    exit(0)


if __name__ == "__main__":
    main()
