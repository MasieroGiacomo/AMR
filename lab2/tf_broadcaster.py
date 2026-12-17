import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

import PyKDL as kdl
import numpy as np

class FramePublisher(Node):

    def __init__(self):
        super().__init__('example_tf_broadcaster')

        self.parent_name = "base_footprint"
        self.child_name = "my_new_frame"

        # TODO (slide "Tf Broadcaster"):
        #  - create a TransformBroadcaster and store it in self.tf_broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)
        #  - create a timer that calls self.publish_frame at 10 Hz (every 0.1 s)
        self.timer = self.create_timer(0.1, self.publish_frame)  # 0.1 seconds = 10 Hz


    def publish_frame(self):
        # TODO (slide "Tf Broadcaster", 2nd page):
        #  1. create a TransformStamped message
        t = TransformStamped()

        #  2. fill the header: stamp (current time from self.get_clock()),
        #     frame_id = parent frame, child_frame_id = child frame
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.parent_name
        t.child_frame_id = self.child_name

        #  3. translation of the child frame w.r.t. the parent: x=1.0, y=0.0, z=1.0
        t.transform.translation.x = 1.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 1.0

        #  4. orientation: a rotation of 45 deg (np.pi/4) around the X axis.
        #     Build it with PyKDL (kdl.Rotation() + DoRotX), get the quaternion
        #     with GetQuaternion() -> (x, y, z, w) and copy it into the message
        rot = kdl.Rotation()
        rot.DoRotX(np.pi/4)

        quat = rot.GetQuaternion()
        
        t.transform.rotation.x = quat[0]
        t.transform.rotation.y = quat[1]
        t.transform.rotation.z = quat[2]
        t.transform.rotation.w = quat[3]

        #  5. send the transform with self.tf_broadcaster.sendTransform(...)
        self.tf_broadcaster.sendTransform(t)

        #  6. check the result in Rviz by adding a TF display

def main():
    rclpy.init()
    node = FramePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()

if __name__ == "__main__":
    main()
