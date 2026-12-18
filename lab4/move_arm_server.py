import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from pymoveit2 import MoveIt2

from lab4_interfaces.srv import MoveToPose

# Gazebo - node move_arm_server - service call - node frame_listener (check reached pose) -
# -node move_arm_client
# ros2 service call /move_to_pose lab4_interfaces/srv/MoveToPose "{target:{position: {x: 0.5, y: 0.0, z: 1.0}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}, cartesian: false}" 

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


class MoveArmServer(Node):

    def __init__(self):
        super().__init__("move_arm_server")

        # MoveIt 2 callbacks (joint states, planning service, execution action)
        # must run while the service callback is waiting for the motion
        moveit2_callback_group = ReentrantCallbackGroup()

        # TODO (slide "Exercise - Part 2: Server Node", see "Pose Goal" in Lab 2):
        #  - create the MoveIt 2 interface and store it in self.moveit2, using the Tiago
        #    parameters above and callback_group=ReentrantCallbackGroup():
        #    its callbacks (joint states, planning, execution) must keep running
        #    while the service callback waits for the motion
        self.moveit2 = MoveIt2(
            node=self,
            joint_names=JOINT_NAMES,
            base_link_name=BASE_LINK_NAME,
            end_effector_name=END_EFFECTOR_NAME,
            group_name=GROUP_NAME,
            callback_group=moveit2_callback_group,
        )
        #  - set the planner: self.moveit2.planner_id = "RRTConnectkConfigDefault"
        self.moveit2.planner_id = "RRTConnectkConfigDefault"

        # TODO (slide "Exercise - Part 2: Server Node"):
        #  - create the service and store it in self.srv:
        #      self.create_service(MoveToPose, "move_to_pose", self.move_to_pose_callback,
        #                          callback_group=MutuallyExclusiveCallbackGroup())
        #    (one request at a time: a new motion cannot start while the arm is moving)
        self.srv = self.create_service(
            MoveToPose,
            "move_to_pose",
            self.move_to_pose_callback,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )

        if not hasattr(self, "srv"):
            self.get_logger().error("self.srv does not exist: complete the TODOs above first")
        else:
            self.get_logger().info("Service /move_to_pose ready")

    def move_to_pose_callback(self, request, response):
        # TODO (slide "Exercise - Part 2: Server Node"):
        #  1. read the target from request.target: position [x, y, z] and
        #     orientation [x, y, z, w], and log it with request.cartesian
        p = request.target.position
        q = request.target.orientation
        position = [p.x, p.y, p.z]
        quat_xyzw = [q.x, q.y, q.z, q.w]
        self.get_logger().info(
            f"Moving to {{position: {position}, quat_xyzw: {quat_xyzw}}}, cartesian: {request.cartesian}"
        )

        #  2. move with self.moveit2.move_to_pose(position=..., quat_xyzw=...,
        #     cartesian=request.cartesian)
        self.moveit2.move_to_pose(position=position, quat_xyzw=quat_xyzw, cartesian=request.cartesian)

        # 3. wait with self.moveit2.wait_until_executed(): it returns True if the
        #     motion succeeded (False if planning or execution failed)
        response.success = self.moveit2.wait_until_executed()

        #  4. fill response.success and response.message, and log the result
        if response.success:
            response.message = "Motion executed"
            self.get_logger().info(response.message)
        else:
            response.message = "Motion failed (planning or execution)"
            self.get_logger().error(response.message)

        return response


def main(args=None):
    rclpy.init(args=args)

    node = MoveArmServer()

    # More than one thread: the service callback blocks while MoveIt 2 callbacks keep running
    executor = MultiThreadedExecutor(4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
