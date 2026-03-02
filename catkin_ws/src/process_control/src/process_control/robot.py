from math import radians

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatus
from dual_arm.srv import AddEnvironment, CoordMoveJS, CoordMoveTS, Grasp
from geometry_msgs.msg import Point, Pose, Quaternion, PoseStamped, TransformStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf.transformations import quaternion_from_euler
import tf2_geometry_msgs


class Robot():

    def __init__(self) -> None:
        self.odom_pose = Pose()
        self.amcl_pose = Pose()
        # self.ac_move_server = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        # while(not self.ac_move_server.wait_for_server(rospy.Duration.from_sec(5.0))):
        #     rospy.loginfo("Waiting for the move_base action server to come up")
        rospy.wait_for_service("/dual_arm/addEnvironment")
        self.add_environment_server = rospy.ServiceProxy("/dual_arm/addEnvironment", AddEnvironment)
        rospy.wait_for_service("/dual_arm/coordMoveTS")
        self.coord_move_server_js = rospy.ServiceProxy("/dual_arm/coordMoveJS", CoordMoveJS)
        rospy.wait_for_service("/dual_arm/coordMoveTS")
        self.coord_move_server_ts = rospy.ServiceProxy("/dual_arm/coordMoveTS", CoordMoveTS)
        rospy.wait_for_service("/dual_arm/grasp")
        self.grasp_server = rospy.ServiceProxy("/dual_arm/grasp", Grasp)

    # def move_to_goal(self, x, y, yaw):
    #     goal = MoveBaseGoal()

    #     # set up the frame parameters
    #     goal.target_pose.header.frame_id = "map"
    #     goal.target_pose.header.stamp = rospy.Time.now()

    #     # moving towards the goal*/
    #     goal.target_pose.pose.position = Point(x, y, 0)
    #     goal.target_pose.pose.orientation = Quaternion(*quaternion_from_euler(0, 0, radians(yaw)))

    #     rospy.loginfo("Sending goal location ...")
    #     self.ac_move_server.send_goal(goal)
    #     self.ac_move_server.wait_for_result(rospy.Duration(120))

    #     if self.ac_move_server.get_state() == GoalStatus.SUCCEEDED:
    #         rospy.loginfo("You have reached the destination")
    #         return True

    #     rospy.loginfo("The robot failed to reach the destination")
    #     return False
    @staticmethod
    def read_grasping_positions(name):
        return rospy.get_param(f"/dual_arm/{name}")

    def add_environment(self, name):

        try:
            env_name = String(name)
            env_pose = Pose()
            env_pose.position.x = 0.
            env_pose.position.y = 0.
            env_pose.position.z = 0.
            env_pose.orientation.x = 0.
            env_pose.orientation.y = 0.
            env_pose.orientation.z = 0.
            env_pose.orientation.w = 1.
            self.add_environment_server(env_name, env_pose)
        except rospy.ServiceException as e:
            rospy.logerr(f"Service call failed: {e}")

    def coord_move_js(self, position_1, position_2): 

        move_goal_config_1 = None
        if position_1 is not None:
            move_goal_config_1 = JointState()
            move_goal_config_1.position = position_1
            move_goal_config_1 = [move_goal_config_1]

        move_goal_config_2 = None
        if position_2 is not None:
            move_goal_config_2 = JointState()
            move_goal_config_2.position = position_2
            move_goal_config_2 = [move_goal_config_2]

        try:
            result = self.coord_move_server_js(move_goal_config_1, move_goal_config_2)
            return result
        except rospy.ServiceException as e:
            rospy.logerr(f"Service call failed: {e}")

    @staticmethod
    def get_ros_pose(pose, transform=None):
        ros_pose = Pose()
        ros_pose.position.x = pose["pos"][0]
        ros_pose.position.y = pose["pos"][1]
        ros_pose.position.z = pose["pos"][2]
        ros_pose.orientation.x = pose["orientation"][0]
        ros_pose.orientation.y = pose["orientation"][1]
        ros_pose.orientation.z = pose["orientation"][2]
        ros_pose.orientation.w = pose["orientation"][3]

        if transform:
            ros_pose_stamped = PoseStamped()
            transform_stamped = TransformStamped()
            transform_stamped.transform.translation.x = transform["translation"][0]
            transform_stamped.transform.translation.y = transform["translation"][1]
            transform_stamped.transform.translation.z = transform["translation"][2]
            transform_stamped.transform.rotation.x = transform["rotation"][0]
            transform_stamped.transform.rotation.y = transform["rotation"][1]
            transform_stamped.transform.rotation.z = transform["rotation"][2]
            transform_stamped.transform.rotation.w = transform["rotation"][3]
            ros_pose_stamped.pose = ros_pose
            ros_pose_stamped_transformed = tf2_geometry_msgs.do_transform_pose(ros_pose_stamped, transform_stamped)
            ros_pose = ros_pose_stamped_transformed.pose
        return ros_pose

    def grasp(self, width_1=None, width_2=None, epsilon=0.01, open_gripper=False):
        grasp_msg = [width_1, width_2, epsilon, open_gripper]
        if width_1 is not None:
            width_1 = [width_1]
        if width_2 is not None:
            width_2 = [width_2]
        grasp_msg = [width_1, width_2, epsilon, open_gripper]
        # grasp_msg.epsilon = epsilon
        # grasp_msg.open_gripper = open_gripper
        try:
            self.grasp_server(*grasp_msg)
        except rospy.ServiceException as e:
            rospy.logerr(f"Service call failed: {e}")

    def coord_move_ts(self, pose_1=None, pose_2=None): 
        try:
            return self.coord_move_server_ts(pose_1, pose_2)
        except rospy.ServiceException as e:
            rospy.logerr(f"Service call failed: {e}")
