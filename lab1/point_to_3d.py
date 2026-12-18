import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Point
from cv_bridge import CvBridge
from rclpy.wait_for_message import wait_for_message
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_ros import TransformException
import numpy as np

## Gazebo - node point_proj - rqt_joint_controller (to see the gripper) - node point_to_3d
class PointProjection2(Node):

    def __init__(self):
        super().__init__('from_2d_point_to_3d')
        self.cam_K = None
        self.cam_D = None
        self.point = None
        self.depth_img = None
        
        self.camera_frame = "head_front_camera_rgb_optical_frame"
        self.gripper_frame = "gripper_grasping_frame"
        self.camera_info_topic = '/head_front_camera/rgb/camera_info'
        
        # TODO (slide "2D Point -> 3D - Setup"):
        #  - create a CvBridge
        #  - subscribe to the registered depth image topic (callback: self.callback)
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(
            Image, ''
            '/head_front_camera/depth_registered/image_raw', 
            self.callback, 1)
        #  - subscribe to "/target_point" published by point_proj (callback: self.callback_point)
        self.point_sub = self.create_subscription(
            Point, '/target_point', self.callback_point, 1)
        
        # TODO: create the TF buffer and listener, to compare your result
        # with the original 3D point
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # ground truth: gripper origin in the camera frame (same frames as point_proj)
        
    def callback_point(self, msg):
        # TODO: store the received 2D point in self.point
        self.point = [msg.x, msg.y]

    def callback(self, msg):
        # TODO (slide "2D Point -> 3D - 3D Point Calculation"):
        #  1. convert the depth image (keep its original encoding)
        self.depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding=msg.encoding)
        
        #  2. the first time, read K and D from the camera_info topic
        if self.cam_K is None:
            ret, info_msg =  wait_for_message(CameraInfo, self, self.camera_info_topic)
            self.cam_K = np.array(info_msg.k).reshape(3,3)
            self.cam_D = np.array(list(info_msg.d))

        #  3. return until a target point has been received
        if self.point is None:
            return
        
        #  4. read the depth at the target pixel (col/row in opencv, roq/col in ros msg)
        #     and compute X, Y, Z with the pinhole model; log the result
        if self.cam_K is not None and self.depth_img is not None:
            depth_value = self.depth_img[int(self.point[1]), # opencv row -> ros row
                                         int(self.point[0])] # opencv col -> ros col  
            # X = Z (u - u0) / fx
            X = depth_value * (self.point[0] - self.cam_K[0,2]) / self.cam_K[0,0]
            # Y = Z (v - v0) / fy
            Y = depth_value * (self.point[1] - self.cam_K[1,2]) / self.cam_K[1,1]
            Z = depth_value
            # Point in 3D in crf
            p_depth = np.array([X, Y, Z], dtype=float)
            self.get_logger().info(f'pixel ({self.point[0]:.1f}, {self.point[1]:.1f}) -> 3D point from depth: {np.round(p_depth, 3)}')

        #  5. compare with the original 3D point: look up the gripper frame in the
        #     camera frame with TF and log the distance between the two points    
            try:
                t = self.tf_buffer.lookup_transform(
                    self.camera_frame, self.gripper_frame, rclpy.time.Time())
            except TransformException:
                self.get_logger().info('Could not transform camera!')
                return
            p_tf = np.array([   # original point given by transformation gripper rf-camera rf
                t.transform.translation.x, 
                t.transform.translation.y, 
                t.transform.translation.z])
            # error between projected point and original point
            error = np.linalg.norm(p_depth - p_tf)
            self.get_logger().info(f'3D point from TF: {np.round(p_tf, 3)}, error: {error:.3f} m')

def main(args=None):
    rclpy.init(args=args)

    pp = PointProjection2()

    rclpy.spin(pp)
    pp.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()