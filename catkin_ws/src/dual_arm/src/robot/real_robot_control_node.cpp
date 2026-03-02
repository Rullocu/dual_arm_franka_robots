/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/robot/RealRobot.hpp"
#include "dual_arm/ros_interface/RosInterface.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <franka/gripper.h>
#include <franka/robot.h>
#include <franka/robot_state.h>
#include <ros/ros.h>
#include <string>

//! Main execution function.
/*!
 * When simulating the robots, no additional node is required. Instead, the RobotInterface is inherited by the
 * GazeboRobot and the RosInterface is a member of the GazeboRobot to be able to "directly connect the RosInterface with
 * the RobotInterface" in the Gazebo plugin.
 *
 * @param argc Count of the command line arguments.
 * @param argv Vector of command line arguments, i.e. the IP addresses.
 * @return Success Flag.
 */
int main(int argc, char* argv[])
{
    // Initialize the ROS node.
    ros::init(argc, argv, "dual_arm_node");
    ros::NodeHandle nh;
    // Load the robot interfaces and gripper interfaces.
    ROS_INFO_STREAM("Robot IP addresses: " << std::string(argv[1]) << " and " << std::string(argv[2]));
    std::array<franka::Robot, NUM_OF_ROBOTS> robotInterfaces
        = { franka::Robot(std::string(argv[1])), franka::Robot(std::string(argv[2])) };
    std::array<franka::Gripper, NUM_OF_ROBOTS> gripperInterfaces
        = { franka::Gripper(std::string(argv[1])), franka::Gripper(std::string(argv[2])) };
    // Read the initial robot and gripper states at start up.
    const std::array<franka::RobotState, NUM_OF_ROBOTS> initialRobotStates
        = { robotInterfaces.at(0).readOnce(), robotInterfaces.at(1).readOnce() };
    const std::array<double, NUM_OF_ROBOTS> initialGripperWidth
        = { gripperInterfaces.at(0).readOnce().width, gripperInterfaces.at(1).readOnce().width };
    // Initialize the interface for both robots and the corresponding ROS interface for motion planning.
    M2A::DualArm::RealRobot realRobotInterface{ std::move(robotInterfaces), std::move(gripperInterfaces) };
    M2A::DualArm::RosInterface dualArmRosInterface(nh, realRobotInterface, realRobotInterface.loadModel());
    // Set the initial robot states.
    for (size_t robID = 0; robID < NUM_OF_ROBOTS; ++robID) {
        dualArmRosInterface.m_motionFramework->setContextManager().setRobotState(
            static_cast<M2A::DualArm::Robot>(robID), initialRobotStates.at(robID),
            dualArmRosInterface.m_motionFramework->getContextManager()
                .getContext()
                .getRobotModelContainer()
                .getFrankaModel());
        dualArmRosInterface.m_motionFramework->setContextManager().setGripperState(initialGripperWidth);
    }
    // Start the two spinners for the robot control and the callbacks.
    ros::AsyncSpinner spinner(2);
    spinner.start();
    ros::waitForShutdown();
    return 0;
}
