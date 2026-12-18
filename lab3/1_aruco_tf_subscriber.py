import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped

from PyKDL import Frame, Vector, Rotation

# Gazebo (put the marker) - rqt_joint_controller (to see the marker) -
# - node aruco detector - rqt_image_view - node 1_aruco_tf_subscriber
# ros2 launch lab3 single.launch.py marker_id:=26 marker_size:=0.09

class ArucoSubscriber(Node):

    def __init__(self):
        super().__init__('aruco_subscriber')

        # TODO (slide "Task 1: Aruco Subscriber Node"):
        #  - create a subscriber to the topic /aruco_single/transform
        #    (message type: TransformStamped) that calls self.callback
        self.subscription = self.create_subscription(
            TransformStamped, 
            '/aruco_single/transform', 
            self.callback, 1)
        self.get_logger().info('Waiting for the Aruco marker on /aruco_single/transform...')

    def callback(self, msg):
        # TODO (slide "Task 1", see "Tip! PyKDL" in Lab 2):
        #  1. build a PyKDL Vector from msg.transform.translation (x, y, z)
        position = Vector(
            msg.transform.translation.x, 
            msg.transform.translation.y, 
            msg.transform.translation.z)
        #  2. build a PyKDL Rotation from msg.transform.rotation
        #     (Rotation.Quaternion(x, y, z, w))
        orientation = Rotation.Quaternion(
            msg.transform.rotation.x, 
            msg.transform.rotation.y, 
            msg.transform.rotation.z, 
            msg.transform.rotation.w) 
        #  3. combine them into a PyKDL Frame (Frame(rotation, vector)):
        #     this is the pose of the marker w.r.t. the camera frame
        #     (msg.header.frame_id)
        frame = Frame(orientation, position)
        #  4. log the frame to check it, e.g. the position (frame.p) and the
        #     RPY angles (frame.M.GetRPY()):
        #       self.get_logger().info(..., throttle_duration_sec=1.0)
        rpy = frame.M.GetRPY()
        self.get_logger().info(
            f'Marker w.r.t. {msg.header.frame_id}: '
            f'position [{frame.p.x():.3f}, {frame.p.y():.3f}, {frame.p.z():.3f}] m, '
            f'RPY [{rpy[0]:.2f}, {rpy[1]:.2f}, {rpy[2]:.2f}] rad',
            throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)

    sub = ArucoSubscriber()

    rclpy.spin(sub)
    sub.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()