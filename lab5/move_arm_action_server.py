import math

import rclpy
from geometry_msgs.msg import Pose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from pymoveit2 import MoveIt2, MoveIt2State

from lab5_interfaces.action import MoveToPose

# Gazebo - node move_arm_action_server - action send_goal - node move_arm_action_client
# ros2 action send_goal --feedback /move_to_pose lab5_interfaces/action/MoveToPose "{target: {position: {x: 0.5, y: 0.0, z: 1.0}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}, cartesian: false}" 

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

# Frequency [Hz] of the feedback published while the arm is moving
FEEDBACK_RATE = 10.0


class MoveArmActionServer(Node):

    def __init__(self):
        super().__init__("move_arm_action_server")

        # MoveIt 2 callbacks (joint states, planning service, execution action)
        # must run while the execute callback is waiting for the motion
        moveit2_callback_group = ReentrantCallbackGroup()

        # Create MoveIt 2 interface
        self.moveit2 = MoveIt2(
            node=self,
            joint_names=JOINT_NAMES,
            base_link_name=BASE_LINK_NAME,
            end_effector_name=END_EFFECTOR_NAME,
            group_name=GROUP_NAME,
            callback_group=moveit2_callback_group,
        )
        self.moveit2.planner_id = "RRTConnectkConfigDefault"

        # TF listener: current pose of the end-effector, sent in the feedback
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Rate of the feedback loop (created once, reused by every goal)
        self.feedback_rate = self.create_rate(FEEDBACK_RATE)

        # True from when a goal is accepted until its execution is finished
        self.busy = False

        # TODO (slide "Exercise: Server Node - Callbacks"):
        #  - create the action server and store it in self.action_server:
        #      ActionServer(self, MoveToPose, "move_to_pose", execute_callback=self.execute_callback,
        #      goal_callback=self.goal_callback, cancel_callback=self.cancel_callback,
        #      callback_group=MutuallyExclusiveCallbackGroup())
        self.action_server = ActionServer(
            self,
            MoveToPose,
            "move_to_pose",
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )

        if not hasattr(self, "action_server"):
            self.get_logger().error("self.action_server does not exist: complete the TODO above first")
        else:
            self.get_logger().info("Action server /move_to_pose ready")

    # goal_callback:    accept or reject a new goal
    def goal_callback(self, goal_request):
        # TODO (slide "Exercise: Server Node - Callbacks"):
        #  one goal at a time:
        #  - if self.busy: log a warning and return GoalResponse.REJECT
        #  - otherwise: set self.busy = True, log, and return GoalResponse.ACCEPT
        #  (self.busy goes back to False in execute_callback, when the goal is finished)

        if self.busy:
            self.get_logger().warn("Goal rejected: another goal is running")
            return GoalResponse.REJECT

        self.busy = True    # back to False at the end of the goal
        self.get_logger().info("Goal accepted")
        return GoalResponse.ACCEPT  # default of rclpy: accept every goal

    # cancel_callback:  accept or reject a cancel request
    def cancel_callback(self, goal_handle):
        # TODO (slide "Exercise: Server Node - Callbacks"):
        #  accept the cancel requests: log and return CancelResponse.ACCEPT
        self.get_logger().info("Cancel request accepted")
        return CancelResponse.ACCEPT

    # execute_callback: run an accepted goal, publish feedback, return the result
    def execute_callback(self, goal_handle):
        try:
            return self.move_to_pose(goal_handle)
        finally:
            # Whatever happened to this goal, the server can accept a new one
            self.busy = False

    def move_to_pose(self, goal_handle):
        # TODO (slide "Exercise: Server Node - Execute Callback"):
        #  1. read the target from goal_handle.request.target: position [x, y, z] and
        #     orientation [x, y, z, w], and goal_handle.request.cartesian; log them
        ###target = goal_handle.request.target -- change from solution
        p = goal_handle.request.target.position
        q = goal_handle.request.target.orientation
        position = [p.x, p.y, p.z]
        quat_xyzw = [q.x, q.y, q.z, q.w]
        cartesian = goal_handle.request.cartesian

        self.get_logger().info(
            f"Moving to {{position: {position}, quat_xyzw: {quat_xyzw}}}, cartesian: {cartesian}"
        )

        # 2. publish a feedback with state "PLANNING" (self.publish_feedback), then plan:
        # trajectory = self.moveit2.plan(position=..., quat_xyzw=..., cartesian=...)
        # - if goal_handle.is_cancel_requested: goal_handle.canceled() and
        # return self.make_result(False, "Goal canceled before execution")
        # - if trajectory is None: goal_handle.abort() and
        # return self.make_result(False, "Planning failed")

        # 3. Plan: blocks until MoveIt 2 returns the trajectory (None if planning failed)
        self.publish_feedback(goal_handle, "PLANNING", position)
        trajectory = self.moveit2.plan(position=position, quat_xyzw=quat_xyzw, cartesian=cartesian)

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return self.make_result(False, "Goal canceled before execution")

        if trajectory is None:
            goal_handle.abort()
            return self.make_result(False, "Planning failed")

        # 4. execute (non-blocking): self.moveit2.execute(trajectory)
        self.moveit2.execute(trajectory)

        # 5. while self.moveit2.query_state() != MoveIt2State.IDLE:
        # - if goal_handle.is_cancel_requested and the state is MoveIt2State.EXECUTING:
        # stop the arm with self.moveit2.cancel_execution() (only once!)
        # - publish a feedback with state "EXECUTING"
        # - self.feedback_rate.sleep()
        cancel_sent = False
        while self.moveit2.query_state() != MoveIt2State.IDLE:
            # cancel_execution() works only after the trajectory has been accepted (EXECUTING)
            if (goal_handle.is_cancel_requested and not cancel_sent and self.moveit2.query_state() == MoveIt2State.EXECUTING):
                self.get_logger().info("Stopping the arm")
                self.moveit2.cancel_execution()
                cancel_sent = True

            self.publish_feedback(goal_handle, "EXECUTING", position)
            self.feedback_rate.sleep()

        # 6. final state of the goal:
        # - self.moveit2.motion_suceeded (spelled this way in pymoveit2):
        # goal_handle.succeed(), return self.make_result(True, "Motion executed")
        # - else, if goal_handle.is_cancel_requested:
        # goal_handle.canceled(), return self.make_result(False, "Motion canceled")
        # - else: goal_handle.abort(), return self.make_result(False, "Motion failed (execution)")
        if self.moveit2.motion_suceeded:
            goal_handle.succeed()
            return self.make_result(True, "Motion executed")

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return self.make_result(False, "Motion canceled")

        goal_handle.abort()
        return self.make_result(False, "Motion failed (execution)")

    def publish_feedback(self, goal_handle, state, target_position):
        current_pose = self.get_end_effector_pose()
        if current_pose is None:
            self.get_logger().warn(
                f"Cannot get the pose of {END_EFFECTOR_NAME}: feedback not published",
                throttle_duration_sec=1.0,
            )
            return
        # TODO (slide "Exercise: Server Node - Feedback"):
        #  1. create the feedback: MoveToPose.Feedback()
        p = current_pose.position
        feedback = MoveToPose.Feedback()
        #  2. fill feedback.state (state), feedback.current_pose (current_pose) and
        #     feedback.distance: math.dist([x, y, z] of current_pose.position, target_position)
        feedback.state = state
        feedback.current_pose = current_pose
        feedback.distance = math.dist([p.x, p.y, p.z], target_position)
        #  3. publish it: goal_handle.publish_feedback(feedback)
        goal_handle.publish_feedback(feedback)

    def get_end_effector_pose(self):
        # Latest transform base_link -> arm_tool_link (see frame_listener in Lab 4)
        try:
            tf = self.tf_buffer.lookup_transform(BASE_LINK_NAME, END_EFFECTOR_NAME, Time())
        except TransformException:
            return None

        pose = Pose()
        pose.position.x = tf.transform.translation.x
        pose.position.y = tf.transform.translation.y
        pose.position.z = tf.transform.translation.z
        pose.orientation = tf.transform.rotation
        return pose

    def make_result(self, success, message):
        result = MoveToPose.Result()
        result.success = success
        result.message = message

        if success:
            self.get_logger().info(message)
        else:
            self.get_logger().warn(message)

        return result


def main(args=None):
    rclpy.init(args=args)

    node = MoveArmActionServer()

    # More than one thread: the execute callback blocks while MoveIt 2, TF and
    # the action server (new goals, cancel requests) keep running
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
