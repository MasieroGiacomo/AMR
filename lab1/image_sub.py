import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

class ImageSubscriber(Node):

    def __init__(self):
        super().__init__('image_subscriber')
        
        # TODO (slide "Image Subscriber"):
        #  - create a CvBridge
        #  - subscribe to the RGB image topic of the head camera
        #    (see slide "Tiago RGBD Head Camera - ROS Topics", or use `ros2 topic list`)
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(
            Image,  # type
            '/head_front_camera/rgb/image_raw', # topic name
            self.callback,  # function to call
            1)

    def callback(self, msg):
        # TODO:
        #  - convert the ROS Image message to an OpenCV image ("bgr8")
        #  - display it with cv2.imshow + cv2.waitKey(1)
        self.img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

        cv2.imshow("Camera Image", self.img)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)

    image_sub = ImageSubscriber()

    rclpy.spin(image_sub)
    image_sub.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()