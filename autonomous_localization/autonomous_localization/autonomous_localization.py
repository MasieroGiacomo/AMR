import rclpy 
import time
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
import numpy as np
from nav_msgs.msg import Odometry

TWO_PI = 6.28
ROTATION_VELOCITY = - 0.6
LINEAR_VELOCITY= 0.2

######### 
# in this node we make the robot move around a bit and we subscribe to the 
# amcl_pose topic to get the covariance of the pose estimate 
# and the odometry topic to get the current pose estimate
# and check the covariance of the amcl_pose topic to see if the robot is localized or not
# When the covariance is below a certain threshold, we can say that the robot is localized.

# different options to move the robot around:
# 1) rotate in place - this is the original option, but it does not work well if the robot is in a corner or against a wall
#       also not the best odometry wise because rotating in place a lot tends to give more slippage and odometry error than moving around a bit
# 2) move forward a bit and rotate - need to do more fwd and less rotate to avoid going to obstacles 
#       does not work super well if not move around a lot
# the other two options i don't know how to implement them :)
#Braitenberg motion
#Wall following (bug algorithms)
#########


class InitialPositionNode(Node):
    def __init__(self):
        super().__init__('initial_position_node')

        # Create subscription to the AMCL pose topic to get inital position 
        self.amcl_subscription = self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self.amcl_callback, 10)

        # Create the publisher for the initial pose
        self.amcl_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, 'initialpose', 10)

        # subscriber reads the odometry data to get the current pose estimate
        self.odometry_subscription = self.create_subscription(
            Odometry, 'odom', self.odom_callback, 10)

        # Create a publisher for robot command velocities
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)

        # initialize parameters and msgs
        self.covariance_threshold = 0.07
        self.covariance_msg = PoseWithCovarianceStamped()
        self.amcl_received = False ### added by jack
        self.tb3_pose = [0.0, 0.0, 0.0]
        self.tb3_orientation = [0.0, 0.0, 0.0, 1.0]

        ### added by jack by copying stuff from odom_callback from slides
        # Initialize covariance manually with high values to say idk where i am
        cov = np.zeros(36, dtype=np.float64)
        cov[0] = 200.0   # varianza su x
        cov[7] = 200.0   # varianza su y
        cov[35] = 1.0    # varianza sull'angolo (yaw)
        self.covariance_values = cov

        self.get_logger().info('Waiting for the initial position...')
        rclpy.spin_once(self, timeout_sec=1) #spin once to handle callbacks to get the actual initial position

    # Callback AMCL: salva la covarianza della posa stimata
    def amcl_callback(self, msg):
        self.amcl_position = msg.pose.pose.position
        self.amcl_orientation = msg.pose.pose.orientation
        self.covariance_msg.pose.covariance = msg.pose.covariance 
        self.amcl_received = True

    # Callback odometria: salva l'orientamento stimato dall'odometria
    def odom_callback(self, odom_msg):
        o = odom_msg.pose.pose.orientation
        self.tb3_orientation = [o.x, o.y, o.z, o.w]

    ### ADDED BY JACK:  Gira i callback per un tempo dato (serve per non perdere i messaggi)
    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

        ### added by jack to replace "time.sleep()" in localization() and rotate() and main() - not 100% convinced

    # Pubblica la posa iniziale su /initialpose
    def publish_initial_pose(self):
        rclpy.spin_once(self, timeout_sec=1)
        msg = PoseWithCovarianceStamped()
        msg.pose.pose.position.x = float(self.tb3_pose[0])
        msg.pose.pose.position.y = float(self.tb3_pose[1])
        msg.pose.pose.position.z = float(self.tb3_pose[2])
        msg.pose.pose.orientation.x = float(self.tb3_orientation[0])
        msg.pose.pose.orientation.y = float(self.tb3_orientation[1])
        msg.pose.pose.orientation.z = float(self.tb3_orientation[2])
        msg.pose.pose.orientation.w = float(self.tb3_orientation[3])
        msg.pose.covariance = self.covariance_values
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        self.amcl_pose_publisher.publish(msg)

    # Ruota finche' la covarianza e' sotto soglia - il che vuol dire che si è localizzato bene
    def localization(self):
        while rclpy.ok():
            self.get_logger().info('Localization in progress...')
            self.move_around()
            # og command from prof
            # rclpy.spin_once(self, timeout_sec=1) 
            ### change by jack 
            self.spin_for(1.0)   # aggiorna la covarianza dal topic amcl_pose
            if self.check_covariance():
                break

    # Controlla la covarianza
    def check_covariance(self):
        if not self.amcl_received: ### added by jack to avoid checking when covariance_msg is not yet "filled"
            self.get_logger().warn('No amcl_pose received yet.')
            return False
        covariance_values = self.covariance_msg.pose.covariance #store the covariance read from the amcl topic
        if np.max(covariance_values) < self.covariance_threshold:
            self.get_logger().info('Covariance below the threshold.')
            self.get_logger().info('Robot is localized.')
            return True
        else:
            self.get_logger().warn('Covariance above the threshold.')
            return False

    # Comandi di moto
    def rotate(self,vel, turns):
        vel_msg = Twist()
        vel_msg.angular.z = ROTATION_VELOCITY
        self.publisher.publish(vel_msg)
        self.get_logger().info('Publishing: "%s"' % vel_msg)
        ### added by jack  
        self.spin_for(turns*TWO_PI / abs(ROTATION_VELOCITY))   # allow some time to rotate
        ### prof og command:
        # time.sleep(- TWO_PI / vel_msg.angular.z)
        self.stop() #stop the robot after rotation


    def move_forward(self,vel,time):
        vel_msg = Twist()
        vel_msg.linear.x = vel
        vel_msg.angular.z = 0.0
        self.publisher.publish(vel_msg)
        self.get_logger().info('Publishing: "%s"' % vel_msg)
        ### added by jack  
        self.spin_for(time)   # allow some time to move forward
        self.stop() #stop the robot after moving forward
        
        
    def move_around(self):
        #option 1:
        # self.rotate(1)  # rotate in place for 1 turn
        #option 2:
        self.move_forward(LINEAR_VELOCITY,2)  # move forward for 2 seconds
        self.rotate(ROTATION_VELOCITY,1.25)  # rotate in place for 1 turn
        

    def stop(self):
        vel_msg = Twist()
        vel_msg.angular.z = 0.0
        vel_msg.linear.x = 0.0
        self.publisher.publish(vel_msg)
        self.get_logger().info('Publishing: "%s"' % vel_msg)


def main():
    rclpy.init()
    node = InitialPositionNode()
    node.spin_for(5.0)            # attende che il sistema sia pronto / che i metodi della classe abbiano fatto tutte le loro letture e calcoli
    node.publish_initial_pose()
    node.localization()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
