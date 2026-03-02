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
#include "dual_arm/utils/PlannerConfig.hpp"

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
    ROS_INFO("Destination of robot is: [%f, %f, %f]", pos[0], pos[1], pos[2]);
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
        ROS_INFO("Destination of robot%d is: [%f, %f, %f]",ii+1, pos[0], pos[1], pos[2]);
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
        ROS_INFO_STREAM("Grasp with first gripper. Grasping Width " << width<< " is sent.");
    }
    graspCall.request.width2.clear();
    if ((robot == M2A::DualArm::Robot::second) || (robot == M2A::DualArm::Robot::dual)) {
        graspCall.request.width2 = std::vector<double>(1, width);
        ROS_INFO_STREAM("Grasp with second gripper. Grasping Width " << width<< " is sent.");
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

//! Read the volumetric error compensation parameters that are defined by a YAML file loaded on the ROS parameter server.
/*!
 * @param name Name of the compensation parameter that have to be read.
 * @return An vector of 12 parameters.
 */
std::vector<double> read_compensation_parameter(std::string name)
{
    std::vector<double> parameterList;
    if (!ros::param::get("/dual_arm/planner_config/" + name, parameterList)) {
        ROS_ERROR("milestone_demo.cpp: Failed to read compensation parameter from yaml.");
    }
    return parameterList;
}

//! Calculate the volumetric error compensation of goal position in world frame using linear interpolation.
/*!
 * @param goalPosition One coordinate (x or y or z) of the robot end effector in goal position in world frame.
 * @return Error compensated coordinate, which can lead the real robot to the goal position.
 */
double compensate_volumetric_error(double goalPosition)
{
    double compensatedPosition = goalPosition + 0.02*goalPosition;
    return compensatedPosition;
}

//! Calculate the volumetric error compensation of goal position in world frame using bilinear interpolation.
/*!
 * @param goal_position The goal position (x y z) of the robot end effector in world frame.
 * @param robot The robot you want to compensate.
 * @return Error compensated coordinates, which can lead the real robot to the goal position.
 */
Eigen::Vector3d compensate_volumetric_error(Eigen::Vector3d goalPosition, const M2A::DualArm::Robot& robot)
{
    std::vector<double> px;
    std::vector<double> py;
    std::vector<double> dx;
    std::vector<double> dy;
    std::vector<double> dz;
    if ( robot == M2A::DualArm::Robot::first ) {
        std::vector<double> error_constant = read_compensation_parameter("volumetricErrorCompensation1");
        if (error_constant.size() != 12) {
            ROS_ERROR("milestone_demo.cpp: volumetricErrorCompensation1 in planner_config file is incorrect");
        }
        px = { -0.64, -0.34 };
        py = { -0.2, 0.0 };
        dx = { error_constant[0], error_constant[1], error_constant[2], error_constant[3] };
        dy = { error_constant[4], error_constant[5], error_constant[6], error_constant[7] };
        dz = { error_constant[8], error_constant[9], error_constant[10], error_constant[11] };
    } else {
        std::vector<double> error_constant = read_compensation_parameter("volumetricErrorCompensation2");
        if (error_constant.size() != 12) {
            ROS_ERROR("milestone_demo.cpp: volumetricErrorCompensation2 in planner_config file is incorrect");
        }
        px = { -0.64, -0.34 };
        py = { 0.0, 0.2 };
        dx = { error_constant[0], error_constant[1], error_constant[2], error_constant[3] };
        dy = { error_constant[4], error_constant[5], error_constant[6], error_constant[7] };
        dz = { error_constant[8], error_constant[9], error_constant[10], error_constant[11] };
    }
    double x = goalPosition[0];
    double y = goalPosition[1];
    double compensatedX =1.0/((px[1]-px[0])*(py[1]-py[0]))*(
            dx[0]*(px[1]-x)*(py[1]-y)+
            dx[1]*(-px[0]+x)*(py[1]-y)+
            dx[2]*(px[1]-x)*(-py[0]+y)+
            dx[3]*(-px[0]+x)*(-py[0]+y)
            );
    double compensatedY =1.0/((px[1]-px[0])*(py[1]-py[0]))*(
            dy[0]*(px[1]-x)*(py[1]-y)+
            dy[1]*(-px[0]+x)*(py[1]-y)+
            dy[2]*(px[1]-x)*(-py[0]+y)+
            dy[3]*(-px[0]+x)*(-py[0]+y)
            );
    double compensatedZ =1.0/((px[1]-px[0])*(py[1]-py[0]))*(
            dz[0]*(px[1]-x)*(py[1]-y)+
            dz[1]*(-px[0]+x)*(py[1]-y)+
            dz[2]*(px[1]-x)*(-py[0]+y)+
            dz[3]*(-px[0]+x)*(-py[0]+y)
            );
    ROS_INFO("Goal position: [%f ,%f ,%f], Compensation: [%f ,%f ,%f]", goalPosition[0], goalPosition[1], goalPosition[2], -compensatedX, -compensatedY, -compensatedZ);
    Eigen::Vector3d compensatedPosition = goalPosition - Eigen::Vector3d(compensatedX, compensatedY, compensatedZ);
    return compensatedPosition;
}

//! Calculate the volumetric error compensation of goal position in world frame using bilinear interpolation.
/*!
 * @param goal_position The goal pose  of the robot end effector in world frame.
 * @param robot The robot you want to compensate.
 * @return Error compensated coordinates, which can lead the real robot to the goal position.
 */
Eigen::Isometry3d compensate_volumetric_error(Eigen::Isometry3d goalPose, const M2A::DualArm::Robot& robot)
{
    auto [pos, orient] = M2A::DualArm::mat2posRot(goalPose);
    Eigen::Vector3d goalPosition = pos;
    Eigen::Vector3d compensatedPosition = compensate_volumetric_error(goalPosition, robot);
    Eigen::Isometry3d compensatedPose = M2A::DualArm::posRot2mat(compensatedPosition, orient);

    return compensatedPose;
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
    ROS_INFO("milestone_demo.cpp: Read the grasping and dropping positions from the ROS parameter server. Press Enter...");
    std::cin.get();
    std::vector<Eigen::Vector3d> basePositions = read_grasping_positions("base_positions");
    std::vector<Eigen::Vector3d> shaftPositions = read_grasping_positions("shaft_positions");
    std::vector<Eigen::Vector3d> boltPositions = read_grasping_positions("bolt_positions");
    std::vector<Eigen::Vector3d> gearPositions = read_grasping_positions("gear_positions");
    std::vector<Eigen::Vector3d> baseDropPositions = read_grasping_positions("base_drop_positions");
    std::vector<Eigen::Vector3d> shaftDropPositions = read_grasping_positions("shaft_drop_positions");
    std::vector<Eigen::Vector3d> boltDropPositions = read_grasping_positions("bolt_drop_positions");
    std::vector<Eigen::Vector3d> gearDropPositions = read_grasping_positions("gear_drop_positions");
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

    // Vision detects storage and klt box
    const Eigen::Isometry3d storageInWorld
        = M2A::DualArm::posRot2mat(Eigen::Vector3d(-0.49, 0, -0.015), Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0));
    const Eigen::Isometry3d kltInWorld
            = M2A::DualArm::posRot2mat(Eigen::Vector3d(0, 0, 0), Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0));
    // In the following, we assume the grasping orientation fixed.
    const Eigen::Quaterniond graspOrient(0, 0.707, -0.707, 0); // x=180 and z=90.

    // Define 14 grasping positions: 7 positions for each robot.
    std::vector<Eigen::Vector3d> robot1GraspPositions = {
            gearPositions.at(0), gearPositions.at(1), basePositions.at(0), shaftPositions.at(0),
            shaftPositions.at(1), boltPositions.at(0), boltPositions.at(1)
    };
    std::vector<Eigen::Vector3d> robot2GraspPositions = {
            gearPositions.at(4), gearPositions.at(5), basePositions.at(2), shaftPositions.at(4),
            shaftPositions.at(5), boltPositions.at(4), boltPositions.at(5)
    };

    // Define 14 dropping positions: 7 positions for each robot.
    std::vector<Eigen::Vector3d> robot1DropPositions = {
            gearDropPositions.at(0), gearDropPositions.at(1), baseDropPositions.at(0), shaftDropPositions.at(0),
            shaftDropPositions.at(1), boltDropPositions.at(0), boltDropPositions.at(1)
    };
    std::vector<Eigen::Vector3d> robot2DropPositions = {
            gearDropPositions.at(2), gearDropPositions.at(3), baseDropPositions.at(1), shaftDropPositions.at(2),
            shaftDropPositions.at(3), boltDropPositions.at(2), boltDropPositions.at(3)
    };

    // Define 7 grasping widths and 7 opening widths for the gripper.
    std::vector<double> graspingWidths = {
            0.003, 0.003, 0.07, 0.003, 0.003, 0.003, 0.003
    };
    std::vector<double> openingWidths = {
            0.04, 0.04, 0.08, 0.04, 0.04, 0.04, 0.04
    };

    // Define 7 preGraspOffsets for the 7 parts. preGraspOffsets are used as preparation positions before and after grasping.
    std::vector<double> preGraspOffsets = {
            0.08, 0.08, 0.1, 0.1, 0.1, 0.1, 0.1
    };

    // Define 7 graspOffsets for the 7 parts. graspOffsets are used to avoid collisions between gripper and storage.
    std::vector<double> graspOffsets = {
            0.003, 0.003, 0.003, 0.003, 0.003, 0.003, 0.003
    };

    //compensation test
    //Eigen::Vector3d pose1 = compensate_volumetric_error(Eigen::Vector3d(0.1, 0.6, 0),M2A::DualArm::Robot::second);
    //ROS_INFO("compensation is: [%f, %f, %f]", pose1[0], pose1[1], pose1[2]);

    /*
    //Debug
    //grasp(M2A::DualArm::Robot::dual, 0.003, graspClient);
    M2A::DualArm::Robot test_robot = M2A::DualArm::Robot::second;
    Eigen::Isometry3d originPose = M2A::DualArm::posRot2mat(Eigen::Vector3d(0.0, 0.0, 0.2 ), graspOrient);
    Eigen::Isometry3d testPose1 = M2A::DualArm::posRot2mat( compensate_volumetric_error(Eigen::Vector3d(-0.64, 0.0, 0.02), test_robot),graspOrient);
    Eigen::Isometry3d testPose2 = M2A::DualArm::posRot2mat( compensate_volumetric_error(Eigen::Vector3d(-0.34, 0.0, 0.02), test_robot),graspOrient);
    Eigen::Isometry3d testPose3 = M2A::DualArm::posRot2mat( compensate_volumetric_error(Eigen::Vector3d(-0.64, 0.2, 0.02), test_robot),graspOrient);
    Eigen::Isometry3d testPose4 = M2A::DualArm::posRot2mat( compensate_volumetric_error(Eigen::Vector3d(-0.34, 0.2, 0.02), test_robot),graspOrient);
    ROS_ERROR("Move to pose 1. Press Enter ...");
    std::cin.get();
    move(test_robot, testPose1, coordMoveTSClient);
    ROS_ERROR("Return to original pose. Press Enter ...");
    std::cin.get();
    move(test_robot, originPose, coordMoveTSClient);

    ROS_ERROR("Move to pose 2. Press Enter ...");
    std::cin.get();
    move(test_robot, testPose2, coordMoveTSClient);
    ROS_ERROR("Return to original pose. Press Enter ...");
    std::cin.get();
    move(test_robot, originPose, coordMoveTSClient);

    ROS_ERROR("Move to pose 3. Press Enter ...");
    std::cin.get();
    move(test_robot, testPose3, coordMoveTSClient);
    ROS_ERROR("Return to original pose. Press Enter ...");
    std::cin.get();
    move(test_robot, originPose, coordMoveTSClient);

    ROS_ERROR("Move to pose 4. Press Enter ...");
    std::cin.get();
    move(test_robot, testPose4, coordMoveTSClient);
    ROS_ERROR("Return to original pose. Press Enter ...");
    std::cin.get();
    move(test_robot, originPose, coordMoveTSClient);
    */


  //Coordmove
//    std::array<Eigen::Isometry3d, 2> testPose_1{
//            M2A::DualArm::posRot2mat(
//                    Eigen::Vector3d(0.34, 0.0, 0.3 ), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0)),
//            M2A::DualArm::posRot2mat(
//                    Eigen::Vector3d(0.1, 0.0, 0.01 ), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0))
//    };
//    ROS_ERROR("Move to pose -1. Press Enter ...");
//    std::cin.get();
//    move(testPose_1, coordMoveTSClient);
//
//    std::array<Eigen::Isometry3d, 2> originalPose{
//            M2A::DualArm::posRot2mat(
//                    Eigen::Vector3d(0.34, 0.0, 0.3 ), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0)),
//            M2A::DualArm::posRot2mat(
//                    Eigen::Vector3d(-0.1, 0.0, 0.3 ), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0))
//    };
//    ROS_ERROR("Return to original pose. Press Enter ...");
//    std::cin.get();
//    move(originalPose, coordMoveTSClient);
//
//
//    std::array<Eigen::Isometry3d, 2> testPose{
//            M2A::DualArm::posRot2mat(
//                    Eigen::Vector3d(0.34, 0.0, 0.3 ), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0)),
//            M2A::DualArm::posRot2mat(
//                    Eigen::Vector3d(0.0, 0.0, 0.01 ), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0))
//    };
//    ROS_ERROR("Move to pose 0. Press Enter ...");
//    std::cin.get();
//    move(testPose, coordMoveTSClient);
//    ROS_ERROR("Return to original pose. Press Enter ...");
//    std::cin.get();
//    move(originalPose, coordMoveTSClient);
//
//    std::array<Eigen::Isometry3d, 2> testPose1{
//            M2A::DualArm::posRot2mat(
//                    Eigen::Vector3d(0.34, 0.0, 0.3 ), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0)),
//            M2A::DualArm::posRot2mat(
//                    Eigen::Vector3d(-0.1, 0.0, 0.01 ), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0))
//    };
//    ROS_ERROR("Move to pose 1. Press Enter ...");
//    std::cin.get();
//    move(testPose1, coordMoveTSClient);
//    ROS_ERROR("Return to original pose. Press Enter ...");
//    std::cin.get();
//    move(originalPose, coordMoveTSClient);
//
//    std::array<Eigen::Isometry3d, 2> testPose2{
//            M2A::DualArm::posRot2mat(
//                    Eigen::Vector3d(0.34, 0.0, 0.3 ), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0)),
//            M2A::DualArm::posRot2mat(
//                    Eigen::Vector3d(-0.2, 0.0, 0.01 ), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0))
//    };
//    ROS_ERROR("Move to pose 2. Press Enter ...");
//    std::cin.get();
//    move(testPose2, coordMoveTSClient);
//    ROS_ERROR("Return to original pose. Press Enter ...");
//    std::cin.get();
//    move(originalPose, coordMoveTSClient);
//
//    std::array<Eigen::Isometry3d, 2> testPose3{
//            M2A::DualArm::posRot2mat(
//                    Eigen::Vector3d(0.34, 0.0, 0.3 ), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0)),
//            M2A::DualArm::posRot2mat(
//                    Eigen::Vector3d(-0.3, 0.0, 0.01 ), Eigen::Quaterniond(0.0, -0.707, 0.707, 0.0))
//    };
//    ROS_ERROR("Move to pose 3. Press Enter ...");
//    std::cin.get();
//    move(testPose3, coordMoveTSClient);
//    ROS_ERROR("Return to original pose. Press Enter ...");
//    std::cin.get();
//    move(originalPose, coordMoveTSClient);

    //Grasp debug
//    for (int i =0; i<7; ++i) {
//        /*
//        ROS_INFO_STREAM("Open gripper " << i+1<< "Width should be "<<openingWidths.at(i)<<". Press Enter...");
//        std::cin.get();
//        openGripper(M2A::DualArm::Robot::dual, openingWidths.at(i), graspClient);
//        ROS_INFO_STREAM("Open gripper finished");
//        ROS_INFO_STREAM("Open gripper again" << i+1<< "Width should be "<<openingWidths.at(i)<<". Press Enter...");
//        std::cin.get();
//        openGripper(M2A::DualArm::Robot::dual, openingWidths.at(i), graspClient);
//         */
//        ROS_INFO_STREAM("Open gripper finished");
//        ROS_INFO_STREAM("Grasp part " << i+1<< ". Press Enter...");
//        std::cin.get();
//        grasp(M2A::DualArm::Robot::dual, graspingWidths.at(i), graspClient);
//        ROS_INFO_STREAM("grasp finished");
//    }

    // Grasp 14 parts and drop them to the klt6150 box.
    for (int i =0; i<7; ++i) {
        ROS_INFO_STREAM("milestone_demo.cpp: Grasp part " << i+1<< ". Press Enter...");
        std::cin.get();
        // Step 1: move the two robots to the pre-grasping positions.
        std::array<Eigen::Isometry3d, 2> preGraspingPoseInWorld{
                compensate_volumetric_error( storageInWorld
                * M2A::DualArm::posRot2mat(robot1GraspPositions.at(i) + Eigen::Vector3d(0.0, 0.0, preGraspOffsets.at(i)), graspOrient), M2A::DualArm::Robot::first),
                compensate_volumetric_error( storageInWorld
                * M2A::DualArm::posRot2mat(robot2GraspPositions.at(i) + Eigen::Vector3d(0.0, 0.0, preGraspOffsets.at(i)), graspOrient), M2A::DualArm::Robot::second)
        };
        move(preGraspingPoseInWorld,  coordMoveTSClient);
//        // Step 2: open the gripper to openingWidths.
//        ROS_INFO_STREAM("milestone_demo.cpp: Open gripper " << i+1<< ". Press Enter...");
//        std::cin.get();
//        openGripper(M2A::DualArm::Robot::dual, openingWidths.at(i), graspClient);
//        // Step 3: move the two robots to the grasping positions.
//        ROS_INFO_STREAM("milestone_demo.cpp: moving to grasp position" << i+1<< ". Press Enter...");
//        std::cin.get();
//        std::array<Eigen::Isometry3d, 2> graspingPoseInWorld{
//                compensate_volumetric_error(storageInWorld
//                * M2A::DualArm::posRot2mat(robot1GraspPositions.at(i) + Eigen::Vector3d(0.0, 0.0, graspOffsets.at(i)), graspOrient), M2A::DualArm::Robot::first),
//                compensate_volumetric_error( storageInWorld
//                * M2A::DualArm::posRot2mat(robot2GraspPositions.at(i) + Eigen::Vector3d(0.0, 0.0, graspOffsets.at(i)), graspOrient),M2A::DualArm::Robot::second)
//        };
//        move(graspingPoseInWorld,  coordMoveTSClient);
//        // Step 4: grasp with the grippers.
//        ROS_INFO_STREAM("milestone_demo.cpp: Grasp  " << i+1<< ". Press Enter...");
//        std::cin.get();
//        grasp(M2A::DualArm::Robot::dual, graspingWidths.at(i), graspClient);
//        // Step 5: lift the grasped parts from storage to pre-grasping positions.
//        ROS_INFO_STREAM("milestone_demo.cpp: lift " << i+1<< ". Press Enter...");
//        std::cin.get();
//        move(preGraspingPoseInWorld,  coordMoveTSClient);
        // Step 6: move the robots to the dropping positions.
        ROS_INFO_STREAM("milestone_demo.cpp: move to drop " << i+1<< ". Press Enter...");
        std::cin.get();
        std::array<Eigen::Isometry3d, 2> droppingPoseInWorld{
                kltInWorld
                * M2A::DualArm::posRot2mat(robot1DropPositions.at(i), graspOrient),
                kltInWorld
                * M2A::DualArm::posRot2mat(robot2DropPositions.at(i), graspOrient)
        };
        move(droppingPoseInWorld,  coordMoveTSClient);
        // Step 7: open the grippers and realise the grasped parts.
        ROS_INFO_STREAM("milestone_demo.cpp: drop " << i+1<< ". Press Enter...");
        std::cin.get();
        openGripper(M2A::DualArm::Robot::dual, openingWidths.at(i), graspClient);
    }





    ros::spinOnce();
    loopRate.sleep();
    return EXIT_SUCCESS;
}
