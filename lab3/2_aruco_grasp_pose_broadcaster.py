import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from PyKDL import Frame, Vector, Rotation
from tf2_ros import TransformException


# Gazebo (put the marker) - Rviz (add TF) - rqt_joint_controller (to see the marker) -
# - node aruco detector - rqt_image_view - node 1_aruco_tf_subscriber - 
# - node 2_aruco_grasp_pose_broadcaster

# ros2 launch lab3 single.launch.py marker_id:=26 marker_size:=0.09

class ArucoGraspBroadcaster(Node):

    def __init__(self):
        super().__init__('aruco_grasp_broadcaster')
        
        self.robot_base_frame = "base_link"
        self.camera_frame = "head_front_camera_rgb_optical_frame"
        self.frame_target_name = "aruco_marker_frame_target"
        self.frame_approach_name = "aruco_marker_frame_approach"
        # set when the first marker message arrives
        self.frame_aruco = None   # camera -> marker (PyKDL Frame), set by get_aruco_callback
        self.t_base = None  # base_link -> camera (TransformStamped), set by timer_tf_base

        # TODO (slides "Task 2: Broadcast TFs" and "Task 2: Broadcast TFs (Hints)"):
        #  - subscribe to /aruco_single/transform (TransformStamped) with self.get_aruco_callback
        self.subscription = self.create_subscription(
            TransformStamped, 
            '/aruco_single/transform', 
            self.get_aruco_callback, 1)
        #  - create a TransformBroadcaster and store it in self.tf_broadcaster (see Lab 2 - tf_broadcaster)
        self.tf_broadcaster = TransformBroadcaster(self)
        #  - create a tf2 Buffer (self.tf_buffer) and a TransformListener (see Lab 1 - point_proj)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        #  - create timers (e.g. every 0.1 s) that call self.timer_tf_base, (lab2 - tf_broadcaster)
        #    self.publish_frame_target and self.publish_frame_approach
        self.timer_approach = self.create_timer(0.1, self.publish_frame_approach)
        self.timer_target = self.create_timer(0.1, self.publish_frame_target)
        self.timer_aruco = self.create_timer(0.1, self.timer_tf_base)

        self.frame_approach = None
        self.frame_target = None
        
    def get_aruco_callback(self, msg):
        # TODO: convert msg into a PyKDL Frame (as in Task 1) and store it in self.frame_aruco
        position = Vector(msg.transform.translation.x, 
                          msg.transform.translation.y, 
                          msg.transform.translation.z)
        orientation = Rotation.Quaternion(msg.transform.rotation.x, 
                                          msg.transform.rotation.y, 
                                          msg.transform.rotation.z, 
                                          msg.transform.rotation.w) 
        self.frame_aruco = Frame(orientation, position)
        # self.frame_aruco = self.get_frame_kdl(msg)

    def get_frame_kdl(self, tf):
        # TODO: convert a TransformStamped (tf) into a PyKDL Frame and return it
        #  1. build a PyKDL Vector from msg.transform.translation (x, y, z)
        pos = [tf.transform.translation.x, 
               tf.transform.translation.y, 
               tf.transform.translation.z]
        #  2. build a PyKDL Rotation from msg.transform.rotation
        #     (Rotation.Quaternion(x, y, z, w))
        quat = [tf.transform.rotation.x,
                tf.transform.rotation.y,
                tf.transform.rotation.z,
                tf.transform.rotation.w]
        #  3. combine them into a PyKDL Frame (Frame(rotation, vector)):
        #     this is the pose of the marker w.r.t. the camera frame
        #     (msg.header.frame_id)
        frame = Frame(Rotation.Quaternion(quat[0], quat[1], quat[2], quat[3]), 
                      Vector(pos[0], pos[1], pos[2]))
        return frame

    def timer_tf_base(self):
        # TODO (see the TF listener of Lab 1 - point_proj):
        #  - look up the transformation base_link -> head_front_camera_rgb_optical_frame
        #    with self.tf_buffer.lookup_transform(...) and store it in self.t_base
        #  - catch the TransformException raised while the transformation is not available yet
        try:
            self.t_base = self.tf_buffer.lookup_transform(self.robot_base_frame, self.camera_frame, rclpy.time.Time())
        except TransformException as ex:
            self.get_logger().info('Could not transform base-camera!')
        return
        
    def publish_frame_approach(self):
        # Nothing to publish until both transformations are known
        if self.t_base is None or self.frame_aruco is None:
            return
        
        # TODO (slide "Task 2: Broadcast TFs (Hints)"):
        #  1. compute T_base_target as in publish_frame_target
        frame_robot = self.get_frame_kdl(self.t_base)
        #  2. add the offset along the z-axis of the marker:
        #     T_base_approach = T_base_target * T_target_approach,
        #     with T_target_approach = Frame(Rotation(), Vector(0, 0, 0.5))
        frame_approach = frame_robot * self.frame_aruco * Frame(Rotation(), Vector(0, 0, 0.5))
        #  3. Task 3 (slide "Task 3: ... (Setup)"): how should this frame be rotated
        #     to grasp the marker from the "top"? (see PyKDL Rotation.DoRotX/Y/Z)
        ### I would rotate the frame og 90 degrees about the y axix (green one in rviz) so that the x axis (red one) points down
        frame_approach.M.DoRotY(np.pi/2)
        #  4. publish the result with self.publish_frame(frame, self.frame_approach_name)
        self.publish_frame(frame_approach, self.frame_approach_name)

    def publish_frame_target(self):
        # Nothing to publish until both transformations are known
        if self.t_base is None:
            return
        if self.frame_aruco is None:
            self.get_logger().info('Waiting for the Aruco marker on /aruco_single/transform...',
                                   throttle_duration_sec=2.0)
            return
        # TODO (slide "Task 2: Broadcast TFs (Hints)"):
        #  1. convert self.t_base into a PyKDL Frame (base_link -> camera)
        frame_robot = self.get_frame_kdl(self.t_base)
        #  2. concatenate the transformations: T_base_target = T_base_camera * T_camera_marker
        frame = frame_robot * self.frame_aruco 
        #  3. publish the result with self.publish_frame(frame, self.frame_target_name)
        self.publish_frame(frame, self.frame_target_name)


    def publish_frame(self, frame, tf_name):
        # TODO (see the tf_broadcaster of Lab 2):
        #  1. create a TransformStamped message
        t = TransformStamped()
        #  2. header: stamp = current time (self.get_clock().now().to_msg()),
        #     frame_id = self.robot_base_frame, child_frame_id = tf_name
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.robot_base_frame
        t.child_frame_id = tf_name
        #  3. translation from frame.p (frame.p.x(), frame.p.y(), frame.p.z())
        t.transform.translation.x = frame.p.x()
        t.transform.translation.y = frame.p.y()
        t.transform.translation.z = frame.p.z()
        #  4. rotation from frame.M.GetQuaternion() -> (x, y, z, w)
        quat = frame.M.GetQuaternion()
        quat = np.array(quat) / np.linalg.norm(quat)
        t.transform.rotation.x = quat[0]
        t.transform.rotation.y = quat[1]
        t.transform.rotation.z = quat[2]
        t.transform.rotation.w = quat[3]
        #  5. send it with self.tf_broadcaster.sendTransform(...)
        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)

    aruco_node = ArucoGraspBroadcaster()

    rclpy.spin(aruco_node)
    aruco_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()