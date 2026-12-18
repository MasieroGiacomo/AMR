import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.parameter import Parameter


def main(args=None):
    rclpy.init(args=args)

    # Nav2 and AMCL run on the simulation clock (/clock): this node too
    node = Node("initial_pose_publisher", parameter_overrides=[Parameter("use_sim_time", value=True)])

    # Initial pose of the robot (base_footprint) in the map frame: x [m], y [m], yaw [deg]
    # ROS parameters: ros2 run lab6 initial_pose_publisher --ros-args -p x:=1.0 -p y:=2.0 -p yaw:=90.0
    x = node.declare_parameter("x", 0.0).value
    y = node.declare_parameter("y", 0.0).value
    yaw_deg = node.declare_parameter("yaw", 0.0).value

    # Uncertainty of the initial pose: standard deviation of x, y [m] and yaw [deg]
    std_xy, std_yaw_deg = 0.5, 15.0

    # Estimate of AMCL: published on /amcl_pose after the initial pose is received
    estimates = []
    node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", estimates.append, 10)

    # AMCL subscribes to /initialpose (the same topic as "2D Pose Estimate" in RViz)
    publisher = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    while publisher.get_subscription_count() == 0:
        node.get_logger().info("Waiting for AMCL to subscribe to /initialpose...")
        rclpy.spin_once(node, timeout_sec=1.0)

    # Wait for the first /clock message, so that the stamp is the simulation time
    while node.get_clock().now().nanoseconds == 0:
        rclpy.spin_once(node, timeout_sec=0.1)

    # TODO (slide "Exercise: initial_pose_publisher"):
    #  1. create the message: msg = PoseWithCovarianceStamped()
    msg = PoseWithCovarianceStamped()
    
    #  2. fill the header: frame_id "map", stamp node.get_clock().now().to_msg()
    msg.header.frame_id = "map"
    msg.header.stamp = node.get_clock().now().to_msg()
    
    #  3. fill msg.pose.pose.position (x, y) and msg.pose.pose.orientation from the yaw:
    #     z = sin(yaw / 2), w = cos(yaw / 2), with the yaw in radians (math.radians(yaw_deg))
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    # planar quaternion
    msg.pose.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2.0)
    msg.pose.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2.0)
    
    #  4. fill the variances on the diagonal of msg.pose.covariance (6x6, row-major:
    #     x, y, z, roll, pitch, yaw): index 0 -> std_xy**2, 7 -> std_xy**2,
    #     35 -> math.radians(std_yaw_deg)**2
    msg.pose.covariance[0] = std_xy**2
    msg.pose.covariance[7] = std_xy**2
    msg.pose.covariance[35] = math.radians(std_yaw_deg) ** 2 # var yaw [rad^2]

    estimates.clear()
    
    #  5. publish it with publisher.publish(msg), and log the initial pose
    publisher.publish(msg)
    node.get_logger().info(f"Initial pose published: x={x:.2f} m, y={y:.2f} m, yaw={yaw_deg:.1f} deg")

    # Wait for the new estimate of AMCL
    start = node.get_clock().now()
    while not estimates and (node.get_clock().now() - start).nanoseconds < 10e9:
        rclpy.spin_once(node, timeout_sec=0.1)

    if not estimates:
        node.get_logger().warn("No estimate on /amcl_pose: is the localization running (slam:=False)?")
    else:
        p = estimates[-1].pose.pose
        cov = estimates[-1].pose.covariance
        yaw = math.degrees(2.0 * math.atan2(p.orientation.z, p.orientation.w))
        node.get_logger().info(
            f"AMCL estimate: x={p.position.x:.2f} m, y={p.position.y:.2f} m, yaw={yaw:.1f} deg "
            f"(std x={math.sqrt(cov[0]):.2f} m, y={math.sqrt(cov[7]):.2f} m, "
            f"yaw={math.degrees(math.sqrt(cov[35])):.1f} deg)"
        )

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
