import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
## Gazebo - node image_pub - rqt_joint_controller (to see the gripper)
class ImagePublisher(Node):

    def __init__(self):
        super().__init__('image_publisher')

        # TODO (slide "Image Publisher"):
        #  - create a CvBridge
        #  - create a publisher on a NEW image topic (e.g. ".../image_raw_flipped")
        #  - subscribe to the RGB image topic of the head camera
        self.bridge = CvBridge()
        self.camera_pub = self.create_publisher(
            Image, # type
            '/head_front_camera/rgb/image_raw_flipped', # topic name
            1)

        self.subscription = self.create_subscription(
            Image, # type
            '/head_front_camera/rgb/image_raw', # topic name
            self.callback, # function to call
            1)

    def callback(self, msg):
        # TODO:
        #  - convert the incoming message to an OpenCV image
        #  - create a new image (e.g. flip it vertically with cv2.flip)
        #  - convert it back to a ROS Image message and publish it
        #  - check the result with rqt_image_view (slide "How to visualize the camera images?")
        self.img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

        img_flipped = cv2.flip(self.img, 0) # just for example
        img_msg = self.bridge.cv2_to_imgmsg(img_flipped, encoding="bgr8")
        self.camera_pub.publish(img_msg)

        cv2.imshow("image", img_flipped)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)

    image_pub = ImagePublisher()

    rclpy.spin(image_pub)
    image_pub.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()