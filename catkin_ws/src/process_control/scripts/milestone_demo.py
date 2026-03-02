#!/usr/bin/env python3  
import rospy
from process_control import Robot # pylint: disable=no-name-in-module


if __name__ == '__main__':
    rospy.init_node('mdma_process', anonymous=False)
    robot = Robot()

    # add environment
    rospy.loginfo("milestone_demo.py: Add Environment. Press Enter...")
    input()
    robot.add_environment("laboratory")
    
    # define world transformation matrix and grasp offset
    storage_in_world = {"translation": [-0.49, 0, -0.015], "rotation": [0.0, 0.0, 0.0, 1.0]}
    pre_grasp_offset = 0.04

    # define drop off poses
    drop_off_poses = {
        "robot_1": {"pos": [0.4, 0.3, 0.3], "orientation": [1.0, 0.0, 0.0, 0.0]},
        "robot_2": {"pos": [0.475, 0.0, 0.2], "orientation": [1.0, 0.0, 0.0, 0.0]}
    }
    drop_off_poses_ros = {}
    drop_off_poses_ros["robot_1"] = robot.get_ros_pose(drop_off_poses["robot_1"])
    drop_off_poses_ros["robot_2"] = robot.get_ros_pose(drop_off_poses["robot_2"])

    # assume grasp orientation as fixed
    grasp_orientation = [0.707, -0.707, 0, 0]

    # read positions from parameter server
    rospy.loginfo("Read grasping positions from ROS parameter server. Press Enter...")
    input()
    grasp_positions = {}
    grasp_positions["gear"]  = robot.read_grasping_positions("gear_positions")
    grasp_positions["bolt"]  = robot.read_grasping_positions("bolt_positions")
    grasp_positions["shaft"]  = robot.read_grasping_positions("shaft_positions")
    grasp_positions["base"] = robot.read_grasping_positions("base_positions")
    
    # grasp all components
    for component, component_positions in grasp_positions.items():
        rospy.loginfo(f"milestone_demo.py: Grasp {component} positions. Press Enter...")
        input()
        for pos in component_positions:
            grasp_pose = {}
            grasp_pose["pos"] = pos
            grasp_pose["pos"][2] += pre_grasp_offset
            grasp_pose["orientation"] = grasp_orientation
            grasp_ros_pose = robot.get_ros_pose(grasp_pose, storage_in_world)
            res = robot.coord_move_ts(None, [grasp_ros_pose])
            rospy.loginfo(f"milestone_demo.py:Result of coord move: {res}")
            robot.grasp(None, 0.01)
            res = robot.coord_move_ts(None, [drop_off_poses_ros["robot_2"]])
            rospy.loginfo(f"milestone_demo.py: Result of coord move: {res}")
            robot.grasp(None, 0.1)
