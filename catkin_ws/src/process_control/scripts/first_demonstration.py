#!/usr/bin/env python3  
import rospy
from process_control import Robot # pylint: disable=no-name-in-module

if __name__ == '__main__':
    rospy.init_node('mdma_process', anonymous=False)
    robot = Robot()
    x_goal = -3.02880191803
    y_goal = 4.02200937271
    yaw_goal = 20
    rospy.loginfo("Start Navigation")
    robot.move_to_goal(x_goal, y_goal, yaw_goal)

    # add environment
    rospy.loginfo("Add Environment")
    robot.add_environment("laboratory")

    # single move in joint space
    rospy.loginfo("Single Move in Joint Space")
    pos_2 = [-1.50, 0.50, 0.20, -1.57, 0.10, 1.57, 0.7853]
    robot.coord_move_js(None, pos_2)

    # coordinate move in joint space
    rospy.loginfo("Dual Move in Joint Space")
    pos_1 = [-1.5, 0.0, 0.0, -1.57, 0.0, 1.57, 0.7853]
    pos_2 = [1.5, 0.0, 0.0, -1.57, 0.0, 1.57, 0.7853]
    robot.coord_move_js(pos_1, pos_2)

    # single move in task space
    rospy.loginfo("Single Move in Task Space")
    pos_1 = [0.3, 0.4, 0.3]
    robot.coord_move_ts(pos_1, None)

    # coordinate move in task space
    rospy.loginfo("Dual Move in Task Space")
    pos_1 = [0.5, 0.2, 0.4]
    pos_2 = [0.5, 0.2, 0.4]
    robot.coord_move_ts(pos_1, pos_2)
