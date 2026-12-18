from threading import Thread
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from pymoveit2 import MoveIt2
import PyKDL as kdl

## Gazebo - Moveit - node basic_pose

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
    node = Node("example_tiago_pose")

    # Target pose of the end effector (arm_tool_link) w.r.t. base_link
    position = [0.6, 0.0, 1.0]
    quat_xyzw = [1.0, 0.0, 0.0, 0.0]

    # TODO (slides "Tip! PyKDL"):
    #  - build a kdl.Rotation from quat_xyzw (Rotation.Quaternion(x, y, z, w))
    rot = kdl.Rotation.Quaternion(quat_xyzw[0], quat_xyzw[1], quat_xyzw[2], quat_xyzw[3])
    #  - build a kdl.Vector from position
    pos_vec= kdl.Vector(position[0],position[1],position[2])

    #  - combine them into a kdl.Frame (Frame(rotation, vector)) and print it
    pose = kdl.Frame(rot, pos_vec)
    print(pose)

    #  - get the quaternion back from the frame (frame.M.GetQuaternion())
    #    and use it as quat_xyzw for the motion below.
    quat_xyzw = pose.M.GetQuaternion()

    # TODO (slide "Pose Goal", 2nd page):
    #  - create a ReentrantCallbackGroup (allows execution of callbacks in parallel without restrictions)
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

    # TODO (slide "Pose Goal", 3rd page):
    #  - spin the node in a background thread with a MultiThreadedExecutor(2);
    #    store the thread in a variable called executor_thread
    #  - wait a bit for initialization: node.create_rate(1.0).sleep()
    executor = rclpy.executors.MultiThreadedExecutor(2)
    executor.add_node(node)
    executor_thread = Thread(target=executor.spin, daemon=True, args=())
    executor_thread.start()
    node.create_rate(1.0).sleep()

    # TODO (optional): scale velocity and acceleration of the joints
    # - scale down velocity and acceleration of joints (percentage of maximum)
    moveit2.max_velocity = 1.0
    moveit2.max_acceleration = 1.0

    # TODO (slide "Pose Goal", 3rd page):
    #  - log the target with node.get_logger().info(...)
    node.get_logger().info(f"Moving to {{position: {list(position)}, quat_xyzw: {list(quat_xyzw)}}}")
    #  - move to the target with moveit2.move_to_pose(position=..., quat_xyzw=...)
    #    (try also cartesian=True: the end effector follows a straight line)
    moveit2.move_to_pose(position=position, quat_xyzw=quat_xyzw)
    #moveit2.move_to_pose(position=position, quat_xyzw=quat_xyzw, cartesian=True)
    #  - wait for the motion to finish with moveit2.wait_until_executed()
    success = moveit2.wait_until_executed()
    if success:
        node.get_logger().info("Done Pose!")
    else:
        node.get_logger().error("Motion failed!")
    rclpy.shutdown()
    # TODO: join the executor thread here (executor_thread.join())
    executor_thread.join()
    exit(0)


if __name__ == "__main__":
    main()
