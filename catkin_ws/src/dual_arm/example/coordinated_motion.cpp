/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

//! Example application that demonstrates a coordinated motion with two FRANKA EMIKA robots.

#include "dual_arm/AddEnvironment.h"
#include "dual_arm/CoordMoveJS.h"
#include "dual_arm/CoordMoveTS.h"
#include <ros/node_handle.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>

//! Main execution function.
int main(int argc, char* argv[])
{
    // Initialize the ROS node and clients.
    ros::init(argc, argv, "dual_move_example");
    ros::NodeHandle nh;
    ros::ServiceClient coordMoveJSClient = nh.serviceClient<dual_arm::CoordMoveJS>("/dual_arm/coordMoveJS");
    coordMoveJSClient.waitForExistence();
    ros::ServiceClient coordMoveTSClient = nh.serviceClient<dual_arm::CoordMoveTS>("/dual_arm/coordMoveTS");
    coordMoveTSClient.waitForExistence();
    ros::ServiceClient addEnvironmentClient = nh.serviceClient<dual_arm::AddEnvironment>("/dual_arm/addEnvironment");
    addEnvironmentClient.waitForExistence();

    // Add environment.
    ROS_INFO("coordinated_motion.cpp: Add the table with the storage as static environment. Press Enter...");
    std::cin.get();
    dual_arm::AddEnvironment addTable;
    addTable.request.name.data = "table_storage";
    addTable.request.pose.position.x = 0.0;
    addTable.request.pose.position.y = 0.0;
    addTable.request.pose.position.z = 0.0;
    addTable.request.pose.orientation.x = 0.0;
    addTable.request.pose.orientation.y = 0.0;
    addTable.request.pose.orientation.z = 0.0;
    addTable.request.pose.orientation.w = 1.0;
    if (!addEnvironmentClient.call(addTable)) {
        ROS_ERROR("coordinated_motion.cpp: Failed to add the table to the environment.");
    }

    ros::Rate loopRate(0.5);

    // ----------------------------------------------------------------------------------------------------------------
    // -------------------------------------------- Joint Space -------------------------------------------------------
    // ----------------------------------------------------------------------------------------------------------------
    // Define the single motion in joint space.
    dual_arm::CoordMoveJS singleMoveJSCall;
    sensor_msgs::JointState singleMoveGoalConfig2;
    singleMoveGoalConfig2.position = { -1.50, 0.50, 0.20, -1.57, 0.10, 1.57, 0.7853 };
    singleMoveJSCall.request.waypoints1.clear();
    singleMoveJSCall.request.waypoints2.emplace_back(singleMoveGoalConfig2);
    // Define the coordinated motion in joint space.
    dual_arm::CoordMoveJS coordMoveJSCall;
    sensor_msgs::JointState coordMoveGoalConfig1;
    coordMoveGoalConfig1.position = { -1.5, 0.0, 0.0, -1.57, 0.0, 1.57, 0.7853 };
    sensor_msgs::JointState coordMoveGoalConfig2;
    coordMoveGoalConfig2.position = { 1.5, 0.0, 0.0, -1.57, 0.0, 1.57, 0.7853 };
    coordMoveJSCall.request.waypoints1.emplace_back(coordMoveGoalConfig1);
    coordMoveJSCall.request.waypoints2.emplace_back(coordMoveGoalConfig2);
    // Start the execution of the program.
    ROS_INFO("coordinated_motion.cpp: Single Motion in Joint Space. Press Enter...");
    std::cin.get();
    if (!coordMoveJSClient.call(singleMoveJSCall)) {
        ROS_ERROR("coordinated_motion.cpp: Failed to call service dual_arm::CoordMoveJS");
    }
    ROS_INFO("coordinated_motion.cpp: Coordinated Motion in Joint Space. Press Enter...");
    std::cin.get();
    if (!coordMoveJSClient.call(coordMoveJSCall)) {
        ROS_ERROR("coordinated_motion.cpp: Failed to call service dual_arm::CoordMoveJS");
    }
    // ----------------------------------------------------------------------------------------------------------------
    // --------------------------------------------- Task Space -------------------------------------------------------
    // ----------------------------------------------------------------------------------------------------------------
    // Define the single motion in task space.
    dual_arm::CoordMoveTS singleMoveTSCall;
    geometry_msgs::Pose singleMoveGoalPose1;
    singleMoveGoalPose1.position.x = 0.3;
    singleMoveGoalPose1.position.y = 0.4;
    singleMoveGoalPose1.position.z = 0.3;
    singleMoveGoalPose1.orientation.x = 1.0;
    singleMoveGoalPose1.orientation.y = 0.0;
    singleMoveGoalPose1.orientation.z = 0.0;
    singleMoveGoalPose1.orientation.w = 0.0;
    singleMoveTSCall.request.waypoints1.emplace_back(singleMoveGoalPose1);
    singleMoveTSCall.request.waypoints2.clear();
    // Define the coordinated motion in task space.
    dual_arm::CoordMoveTS coordMoveTSCall;
    geometry_msgs::Pose coordMoveGoalPose1;
    coordMoveGoalPose1.position.x = 0.5;
    coordMoveGoalPose1.position.y = 0.2;
    coordMoveGoalPose1.position.z = 0.4;
    coordMoveGoalPose1.orientation.x = 1.0;
    coordMoveGoalPose1.orientation.y = 0.0;
    coordMoveGoalPose1.orientation.z = 0.0;
    coordMoveGoalPose1.orientation.w = 0.0;
    geometry_msgs::Pose coordMoveGoalPose2;
    coordMoveGoalPose2.position.x = 0.5;
    coordMoveGoalPose2.position.y = 0.2;
    coordMoveGoalPose2.position.z = 0.4;
    coordMoveGoalPose2.orientation.x = 1.0;
    coordMoveGoalPose2.orientation.y = 0.0;
    coordMoveGoalPose2.orientation.z = 0.0;
    coordMoveGoalPose2.orientation.w = 0.0;
    coordMoveTSCall.request.waypoints1.emplace_back(coordMoveGoalPose1);
    coordMoveTSCall.request.waypoints2.emplace_back(coordMoveGoalPose2);
    // Start the execution of the program.
    ROS_INFO("coordinated_motion.cpp: Single Motion in Task Space. Press Enter...");
    std::cin.get();
    if (!coordMoveTSClient.call(singleMoveTSCall)) {
        ROS_ERROR("coordinated_motion.cpp: Failed to call service dual_arm::CoordMoveTS");
    }
    ROS_INFO("coordinated_motion.cpp: Coordinated Motion in Task Space. Press Enter...");
    std::cin.get();
    if (!coordMoveTSClient.call(coordMoveTSCall)) {
        ROS_ERROR("coordinated_motion.cpp: Failed to call service dual_arm::CoordMoveTS");
    }
    // ----------------------------------------------------------------------------------------------------------------
    // End Loop:
    ros::spinOnce();
    loopRate.sleep();
    return EXIT_SUCCESS;
}
