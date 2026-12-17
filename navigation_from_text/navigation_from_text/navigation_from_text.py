import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node


class NavigatorFromTextfile(Node):
    def __init__(self):
        super().__init__('action_server_control')
        self.nav_to_pose_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose')
        ### added : initialize variables to avoid AttributeError
        self.goal_handle = None
        self.result_future = None
        self.feedback = None
        self.status = None
        self.info('Init completed')

    # ISend a NavToPose action request and waits for completion and returns True if the goal was accepted, False otherwise
    def goToPose(self, pose):
        self.debug("Waiting for 'NavigateToPose' action server")
        while not self.nav_to_pose_client.wait_for_server(timeout_sec=1.0):
            self.info("'NavigateToPose' server not available, waiting...")

        goal_msg = NavigateToPose.Goal() ### initialize empty goal message
        goal_msg.pose = pose ### set pose

        self.info('Navigating to goal: ' + str(pose.pose.position.x)
                  + ' ' + str(pose.pose.position.y) + '...')
        send_goal_future = self.nav_to_pose_client.send_goal_async(
            goal_msg, self._feedbackCallback) ### send goal asynchronously with feedback callback
        
        rclpy.spin_until_future_complete(self, send_goal_future) ### wait for the action to end 
        self.goal_handle = send_goal_future.result()

        if not self.goal_handle.accepted:
            self.error('Goal to ' + str(pose.pose.position.x) + ' '
                       + str(pose.pose.position.y) + ' was rejected!')
            return False

        self.result_future = self.goal_handle.get_result_async() ### store the result of the goal 
        return True

    ### Annulla il goal corrente - viene chiamato se la navigazione dura troppo in navigation()
    def cancelNav(self):
        self.info('Canceling current goal.')
        if self.result_future and self.goal_handle: ### meaning a goal is currently being processed
            future = self.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, future)

    # True quando la navigazione e' finita
    def isNavComplete(self):
        if not self.result_future:   # task annullato o completato
            return True
        rclpy.spin_until_future_complete(
            self, self.result_future, timeout_sec=0.10) ### wait for the result of the goal for 0.1 seconds
        if self.result_future.result():
            self.status = self.result_future.result().status
            if self.status != GoalStatus.STATUS_SUCCEEDED:
                self.info('Goal failed with status code: {0}'.format(self.status))
            return True
        return False   # ancora in corso

    def getFeedback(self):
        return self.feedback

    def getResult(self):
        return self.status

    # Aspetta che Nav2 sia attivo
    def waitUntilNav2Active(self):
        self.info('Wait for Nav2 to be ready...')
        self._waitForNodeToActivate('amcl')
        self._waitForNodeToActivate('bt_navigator')
        self.info('Nav2 is ready for use!')

    # Aspetta che un nodo lifecycle diventi "active"
    def _waitForNodeToActivate(self, node_name):
        self.debug('Waiting for ' + node_name + ' to become active..')
        node_service = node_name + '/get_state'
        state_client = self.create_client(GetState, node_service)
        while not state_client.wait_for_service(timeout_sec=1.0):
            self.info(node_service + ' service not available, waiting...')

        req = GetState.Request()
        state = 'unknown'
        while state != 'active':
            self.debug('Getting ' + node_name + ' state...')
            future = state_client.call_async(req)
            rclpy.spin_until_future_complete(self, future)
            if future.result() is not None:
                state = future.result().current_state.label
                self.debug('Result of get_state: %s' % state)
            if state != 'active':
                time.sleep(2)

    # Callback e log di default
    def _feedbackCallback(self, msg):
        self.feedback = msg.feedback

    def info(self, msg):
        self.get_logger().info(msg)

    def warn(self, msg):
        self.get_logger().warn(msg)

    def error(self, msg):
        self.get_logger().error(msg)

    def debug(self, msg):
        self.get_logger().debug(msg)

    # Stampa il tempo stimato e annulla se dura troppo
    def navigation(self):
        i = 0
        while not self.isNavComplete(): #while its not complete
            i = i + 1
            feedback = self.getFeedback()
            if feedback and i % 5 == 0: #show me the ETA every 5 iterations
                eta = Duration.from_msg(
                    feedback.estimated_time_remaining).nanoseconds / 1e9
                self.info('Estimated time of arrival: {0:.0f} seconds.'.format(eta))
                if Duration.from_msg(feedback.navigation_time) > Duration(seconds=600.0):
                    self.cancelNav()

        result = self.getResult() ### after completion, show me the result
        if result == GoalStatus.STATUS_SUCCEEDED:
            self.info('Goal succeeded!')
        elif result == GoalStatus.STATUS_CANCELED:
            self.info('Goal was canceled!')
        elif result == GoalStatus.STATUS_ABORTED:
            self.info('Goal failed!')
        else:
            self.info('Goal has an invalid return status!')


def main(args=None):
    rclpy.init(args=args)
    navigator = NavigatorFromTextfile()
    navigator.waitUntilNav2Active()

    ### get the goals from the text file and send the goals one by one 
    path_to_textfile = os.path.expanduser(
        '/tiago_ws/src/navigation_from_text/goals.txt') #### SPECIFY THE PATH TO THE TEXT FILE HERE

    if os.path.exists(path_to_textfile):
        with open(path_to_textfile, 'r') as file:
            lines = [l for l in file.readlines() if l.strip()]

        for line in lines:
            goal = line.split()
            goal_x = float(goal[0])
            goal_y = float(goal[1])
            goal_w = float(goal[2])

            goal_pose = PoseStamped()
            goal_pose.header.frame_id = 'map'
            goal_pose.header.stamp = navigator.get_clock().now().to_msg()
            goal_pose.pose.position.x = goal_x
            goal_pose.pose.position.y = goal_y
            goal_pose.pose.orientation.w = goal_w

            if navigator.goToPose(goal_pose):
                navigator.navigation()
            time.sleep(2)   # una piccola pausa

        navigator.info('All the ' + str(len(lines)) + ' goals processed')
    else:
        navigator.info("The specified path doesn't exist")

    navigator.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
