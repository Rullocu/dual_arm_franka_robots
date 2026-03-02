/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

//! Example application that simulates parts of the demonstration of the second milestone in the KME project.

#include "dual_arm/AddEnvironment.h"
#include "dual_arm/CoordMoveJS.h"
#include "dual_arm/CoordMoveTS.h"
#include "dual_arm/Grasp.h"
#include "dual_arm/utils/utility_functions.hpp"
#include <Eigen/Geometry>
#include <ros/node_handle.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <unordered_map>

//! Move a specific robot to a given pose w.r.t. world frame.
/*!
 * @param robot Robot that should move.
 * @param pose Goal pose of the TCP w.r.t. the world frame.
 * @param moveClient Client that calls the motion server.
 */
void move(const M2A::DualArm::Robot& robot, const Eigen::Isometry3d& pose, ros::ServiceClient& moveClient)
{
    // Define the single motion in task space.
    dual_arm::CoordMoveTS moveCall;
    geometry_msgs::Pose goalPose;
    auto [pos, orient] = M2A::DualArm::mat2posRot(pose);
    goalPose.position.x = pos[0];
    goalPose.position.y = pos[1];
    goalPose.position.z = pos[2];
    goalPose.orientation.x = orient.x();
    goalPose.orientation.y = orient.y();
    goalPose.orientation.z = orient.z();
    goalPose.orientation.w = orient.w();
    if (robot == M2A::DualArm::Robot::first) {
        moveCall.request.waypoints1.emplace_back(goalPose);
        moveCall.request.waypoints2.clear();
    } else {
        moveCall.request.waypoints1.clear();
        moveCall.request.waypoints2.emplace_back(goalPose);
    }
    if (!moveClient.call(moveCall)) {
        ROS_ERROR("milestone_demo.cpp: Failed to call service dual_arm::CoordMoveTS");
    }
}

//! Move the robots to given poses w.r.t. world frame.
/*!
 * @param poses Goal poses of the TCPs w.r.t. the world frame.
 * @param moveClient Client that calls the motion server.
 */
void move(const std::array<Eigen::Isometry3d, 2>& poses, ros::ServiceClient& moveClient)
{
    // Define the single motion in task space.
    dual_arm::CoordMoveTS moveCall;
    moveCall.request.waypoints1.clear();
    moveCall.request.waypoints2.clear();
    std::array<geometry_msgs::Pose, 2> goalPoses;
    for (size_t ii = 0; ii < poses.size(); ++ii) {
        auto [pos, orient] = M2A::DualArm::mat2posRot(poses.at(ii));
        goalPoses.at(ii).position.x = pos[0];
        goalPoses.at(ii).position.y = pos[1];
        goalPoses.at(ii).position.z = pos[2];
        goalPoses.at(ii).orientation.x = orient.x();
        goalPoses.at(ii).orientation.y = orient.y();
        goalPoses.at(ii).orientation.z = orient.z();
        goalPoses.at(ii).orientation.w = orient.w();
    }
    moveCall.request.waypoints1.emplace_back(goalPoses.at(0));
    moveCall.request.waypoints2.emplace_back(goalPoses.at(1));
    if (!moveClient.call(moveCall)) {
        ROS_ERROR("milestone_demo.cpp: Failed to call service dual_arm::CoordMoveTS");
    }
}

//! Grasp with a specific robot.
/*!
 * @param robot Robot that should grasp.
 * @param width Grasping width.
 * @param graspClient Client that calls the grasp server.
 */
void grasp(const M2A::DualArm::Robot& robot, double width, ros::ServiceClient& graspClient)
{
    dual_arm::Grasp graspCall;
    graspCall.request.epsilon = 0.01;
    graspCall.request.open_gripper = false;
    graspCall.request.width1.clear();
    if ((robot == M2A::DualArm::Robot::first) || (robot == M2A::DualArm::Robot::dual)) {
        graspCall.request.width1 = std::vector<double>(1, width);
    }
    graspCall.request.width2.clear();
    if ((robot == M2A::DualArm::Robot::second) || (robot == M2A::DualArm::Robot::dual)) {
        graspCall.request.width2 = std::vector<double>(1, width);
    }
    if (!graspClient.call(graspCall)) {
        ROS_ERROR("milestone_demo.cpp: Failed to call service dual_arm::Grasp");
    }
}

//! Open gripper of a specific robot.
/*!
 * @param robot Robot that should open its gripper.
 * @param width Opening width.
 * @param graspClient Client that calls the grasp server.
 */
void openGripper(const M2A::DualArm::Robot& robot, double width, ros::ServiceClient& graspClient)
{
    dual_arm::Grasp graspCall;
    graspCall.request.open_gripper = true;
    graspCall.request.width1.clear();
    if ((robot == M2A::DualArm::Robot::first) || (robot == M2A::DualArm::Robot::dual)) {
        graspCall.request.width1 = std::vector<double>(1, width);
    }
    graspCall.request.width2.clear();
    if ((robot == M2A::DualArm::Robot::second) || (robot == M2A::DualArm::Robot::dual)) {
        graspCall.request.width2 = std::vector<double>(1, width);
    }
    if (!graspClient.call(graspCall)) {
        ROS_ERROR("milestone_demo.cpp: Failed to call service dual_arm::Grasp");
    }
}

//! Read grasping positions that are defined by a YAML file loaded on the ROS parameter server.
/*!
 * @param name Name of the gear assembly part whose positions have to be read.
 * @return Container with one position per part.
 */
std::vector<Eigen::Vector3d> read_grasping_positions(std::string name)
{
    XmlRpc::XmlRpcValue positionList;
    ros::param::get("/dual_arm/" + name, positionList);
    std::vector<Eigen::Vector3d> graspingPositions(positionList.size(), Eigen::Vector3d::Zero());
    for (int ii = 0; ii < positionList.size(); ++ii) { // NOLINT
        XmlRpc::XmlRpcValue positionInfo = positionList[ii];
        graspingPositions.at(ii) = Eigen::Vector3d{ positionInfo[0], positionInfo[1], positionInfo[2] };
    }
    return graspingPositions;
}

//! Main execution function.
int main(int argc, char* argv[])
{
    // Initialize the ROS node and clients.
    ros::init(argc, argv, "milestone_demo");
    ros::NodeHandle nh;
    ros::ServiceClient coordMoveJSClient = nh.serviceClient<dual_arm::CoordMoveJS>("/dual_arm/coordMoveJS");
    coordMoveJSClient.waitForExistence();
    ros::ServiceClient coordMoveTSClient = nh.serviceClient<dual_arm::CoordMoveTS>("/dual_arm/coordMoveTS");
    coordMoveTSClient.waitForExistence();
    ros::ServiceClient graspClient = nh.serviceClient<dual_arm::Grasp>("/dual_arm/grasp");
    graspClient.waitForExistence();
    ros::ServiceClient addEnvironmentClient = nh.serviceClient<dual_arm::AddEnvironment>("/dual_arm/addEnvironment");
    addEnvironmentClient.waitForExistence();

    // Read the grasping positions of the gear parts from the ROS parameter server.
    ROS_INFO("milestone_demo.cpp: Read the grasping positions from the ROS parameter server. Press Enter...");
    std::cin.get();
    std::vector<Eigen::Vector3d> basePositions = read_grasping_positions("base_positions");
    std::vector<Eigen::Vector3d> shaftPositions = read_grasping_positions("shaft_positions");
    std::vector<Eigen::Vector3d> boltPositions = read_grasping_positions("bolt_positions");
    std::vector<Eigen::Vector3d> gearPositions = read_grasping_positions("gear_positions");
    std::unordered_map<std::string, std::vector<Eigen::Vector3d>> graspPositions{ { "base", basePositions },
        { "shaft", shaftPositions }, { "bolt", boltPositions }, { "gear", gearPositions } };

    // Add the environment.
    ROS_INFO("milestone_demo.cpp: Add the table with the storage as static environment. Press Enter...");
    std::cin.get();
    dual_arm::AddEnvironment addTable;
    addTable.request.name.data = "table_empty";
    addTable.request.pose.position.x = 0.0;
    addTable.request.pose.position.y = 0.0;
    addTable.request.pose.position.z = 0.0;
    addTable.request.pose.orientation.x = 0.0;
    addTable.request.pose.orientation.y = 0.0;
    addTable.request.pose.orientation.z = 0.0;
    addTable.request.pose.orientation.w = 1.0;
    if (!addEnvironmentClient.call(addTable)) {
        ROS_ERROR("milestone_demo.cpp: Failed to add the table to the environment.");
    }

    ros::Rate loopRate(0.5);

    // Vision detects storage.
    const Eigen::Isometry3d storageInWorld
        = M2A::DualArm::posRot2mat(Eigen::Vector3d(-0.49, 0, -0.015), Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0));
    // In the following, we assume the grasping orientation fixed.
    const Eigen::Quaterniond graspOrient(0, 0.707, -0.707, 0); // x=180 and z=90.
    // Hard-coded drop-off poses.
    std::array<Eigen::Isometry3d, NUM_OF_ROBOTS> dropOffPoses{
        M2A::DualArm::posRot2mat(Eigen::Vector3d(0.4, 0.3, 0.3), Eigen::Quaterniond(0.0, 1.0, 0.0, 0.0)),
        M2A::DualArm::posRot2mat(Eigen::Vector3d(0.475, 0.0, 0.2), Eigen::Quaterniond(0.0, 1.0, 0.0, 0.0)),
    };
    // Translation of the pre grasp pose along z.
    const double preGraspOffset = 0.04;
    // Transformation of the two calibration cubes w.r.t. the world.
    std::array<Eigen::Isometry3d, 2> calibrationCubesPreGraspingPoseInWorld{
        M2A::DualArm::posRot2mat(
            Eigen::Vector3d(-0.34, 0.0, 0.01 + preGraspOffset), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0)),
        M2A::DualArm::posRot2mat(
            Eigen::Vector3d(0.0, 0.0, 0.01 + preGraspOffset), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0))
    };
    std::array<Eigen::Isometry3d, 2> calibrationCubesGraspingPoseInWorld{
        M2A::DualArm::posRot2mat(Eigen::Vector3d(-0.34, 0.0, 0.01), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0)),
        M2A::DualArm::posRot2mat(Eigen::Vector3d(0.0, 0.0, 0.01), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0))
    };

    // Move the robots to the calibration cubes.
    ROS_INFO("milestone_demo.cpp: Move to Calibration Cubes. Press Enter...");
    std::cin.get();
    openGripper(M2A::DualArm::Robot::dual, 0.05, graspClient);
    move(calibrationCubesPreGraspingPoseInWorld, coordMoveTSClient);
    move(calibrationCubesGraspingPoseInWorld, coordMoveTSClient);
    grasp(M2A::DualArm::Robot::dual, 0.003, graspClient);
    openGripper(M2A::DualArm::Robot::dual, 0.05, graspClient);
    move(calibrationCubesPreGraspingPoseInWorld, coordMoveTSClient);
    ROS_INFO("milestone_demo.cpp: Move to Calibration Cubes. Press Enter...");
    std::cin.get();
    std::reverse(calibrationCubesPreGraspingPoseInWorld.begin(), calibrationCubesPreGraspingPoseInWorld.end());
    std::reverse(calibrationCubesGraspingPoseInWorld.begin(), calibrationCubesGraspingPoseInWorld.end());
    move(calibrationCubesPreGraspingPoseInWorld, coordMoveTSClient);
    move(calibrationCubesGraspingPoseInWorld, coordMoveTSClient);
    grasp(M2A::DualArm::Robot::dual, 0.003, graspClient);
    openGripper(M2A::DualArm::Robot::dual, 0.05, graspClient);
    move(calibrationCubesPreGraspingPoseInWorld, coordMoveTSClient);

    // Grasp all the components.
    for (auto it = graspPositions.begin(); it != graspPositions.end(); ++it) {
        ROS_INFO_STREAM("milestone_demo.cpp: Grasp " << it->first << "s. Press Enter...");
        for (const auto& pos : it->second) {
            M2A::DualArm::Robot robot{ M2A::DualArm::Robot::second };
            Eigen::Isometry3d graspingPoseInWorld = storageInWorld
                * M2A::DualArm::posRot2mat(pos + Eigen::Vector3d(0.0, 0.0, preGraspOffset), graspOrient);
            move(robot, graspingPoseInWorld, coordMoveTSClient);
            openGripper(robot, 0.04, graspClient);
            // ToDo: Move to Grasp.
            grasp(robot, 0.003, graspClient);
            move(robot, dropOffPoses.at(robot), coordMoveTSClient);
            openGripper(robot, 0.05, graspClient);
            openGripper(robot, 0.01, graspClient);
        }
    }

    ros::spinOnce();
    loopRate.sleep();
    return EXIT_SUCCESS;
}
