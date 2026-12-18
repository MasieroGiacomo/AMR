from threading import Thread
import time
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from pymoveit2 import MoveIt2
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

# Gazebo (put the marker) - Rviz (add TF) - rqt_joint_controller (to see the marker) -
# - node aruco detector - rqt_image_view - node 1_aruco_tf_subscriber - 
# - node 2_aruco_grasp_pose_broadcaster

class TiagoArucoGrasp(Node):

    def __init__(self):
        super().__init__('tiago_aruco_grasp')
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        #self.timer_target = self.create_timer(0.1, self.timer_target)

        self.robot_base_frame = "base_link"
        self.target_frame = "aruco_marker_frame_approach"

        # Create callback group that allows execution of callbacks in parallel without restrictions
        callback_group = ReentrantCallbackGroup()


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

        # TODO (slide "Task 3", see the pymoveit2 slides of Lab 2 - basic_pose):
        #  - create the MoveIt 2 interface and store it in self.moveit2, with:
        #      node=self, joint_names=JOINT_NAMES, base_link_name=self.robot_base_frame,
        #      end_effector_name="gripper_grasping_frame", group_name="arm_torso",
        #      callback_group=callback_group
        self.moveit2 = MoveIt2(
            node=self,
            joint_names=JOINT_NAMES,
            base_link_name=self.robot_base_frame,
            end_effector_name="gripper_grasping_frame",
            group_name="arm_torso",
            callback_group=callback_group,
        )
        #  - set the planner: self.moveit2.planner_id = "RRTConnectkConfigDefault"
        self.moveit2.planner_id = "RRTConnectkConfigDefault"

        # Spin the node in background thread(s) and wait a bit for initialization
        self.mt_executor = rclpy.executors.MultiThreadedExecutor(2)
        self.mt_executor.add_node(self)
        self.executor_thread = Thread(target=self.mt_executor.spin, daemon=True, args=())
        self.executor_thread.start()

        # Wait until MoveIt 2 is discovered: pymoveit2 fails (or waits forever) if the request
        # is sent before the planning service and the execution action are ready
        if not (self.moveit2._plan_kinematic_path_service.wait_for_service(timeout_sec=10.0)
                and self.moveit2._execute_trajectory_action_client.wait_for_server(timeout_sec=10.0)):
            self.get_logger().error('MoveIt 2 is not available: is the simulation (move_group) running?')
            return
        time.sleep(1.0)  # let the connections settle

        self.move_to_pose()

    def move_to_pose(self):
        # TODO (slide "Task 3: Move the Robot to the Aruco Marker"):
        #  1. look up the transformation base_link -> aruco_marker_frame_approach
        #     (self.tf_buffer.lookup_transform, with a timeout, e.g.
        #     rclpy.duration.Duration(seconds=2)); if it raises a TransformException,
        #     log an error (is 2_aruco_grasp_pose_broadcaster running?) and return
        try:
            t_target = self.tf_buffer.lookup_transform(self.robot_base_frame, 
                                                       self.target_frame, 
                                                       rclpy.time.Time(), 
                                                       rclpy.duration.Duration(seconds=2))
        except TransformException as e:
            self.get_logger().error(f'Could not find {self.target_frame}: is 2_aruco_grasp_pose_broadcaster '
                                    f'running and the marker detected? ({e})')
            return
        #  2. extract the position [x, y, z] and the quaternion [x, y, z, w]
        pos = [t_target.transform.translation.x, 
               t_target.transform.translation.y, 
               t_target.transform.translation.z]
        quat = [t_target.transform.rotation.x,
                t_target.transform.rotation.y,
                t_target.transform.rotation.z,
                t_target.transform.rotation.w]

        #  3. move the end effector there with self.moveit2.move_to_pose(position=..., quat_xyzw=...)
        self.get_logger().info(f'Moving gripper_grasping_frame to {self.target_frame}: 'f'position {[round(p, 3) for p in pos]}, quat_xyzw {[round(q, 3) for q in quat]}')
        self.moveit2.move_to_pose(position=pos, quat_xyzw=quat)
        #  4. wait for the motion with self.moveit2.wait_until_executed():
        #     it returns True if the motion succeeded, so log the result
        if self.moveit2.wait_until_executed():
            self.get_logger().info('Motion succeeded.')
        else:
            self.get_logger().error('Motion failed: planning or execution did not succeed (is the pose reachable?)')


def main(args=None):
    rclpy.init(args=args)

    # The node moves the arm once in its constructor, then the program exits
    tiago_move_node = TiagoArucoGrasp()

    tiago_move_node.mt_executor.shutdown()
    tiago_move_node.executor_thread.join()
    tiago_move_node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
