/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/robot/RealRobot.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <franka/exception.h>
#include <franka/model.h>
#include <thread>

//! Specialized constructor that connects the RobotInterface two the IPs of the two controllers.
M2A::DualArm::RealRobot::RealRobot(std::array<franka::Robot, NUM_OF_ROBOTS>&& robotInterfaces,
    std::array<franka::Gripper, NUM_OF_ROBOTS>&& gripperInterfaces)
    : m_robots{ std::move(robotInterfaces) }
    , m_grippers{ std::move(gripperInterfaces) }
{
}

//! Executes a motion using a defined motion controller.
bool M2A::DualArm::RealRobot::move(const MotionFramework& motionFramework, unsigned int plannerIndex)
{
    bool success = true;
    // Parallel multi-threaded execution of the control functions.
    std::vector<std::thread> controlThreads;
    controlThreads.reserve(NUM_OF_ROBOTS);
    for (size_t robID = 0; robID < NUM_OF_ROBOTS; ++robID) {
        controlThreads.emplace_back(std::thread([this, &motionFramework, &plannerIndex, robID, &success]() {
            try {
                m_robots.at(robID).control([&motionFramework, &plannerIndex, robID](
                                               const franka::RobotState& state, franka::Duration duration) {
                    return (
                        std::get<franka::JointVelocities>(motionFramework.getMotionController(plannerIndex)
                                                              ->
                                                              operator()(static_cast<Robot>(robID), state, duration)));
                });
            } catch (const franka::Exception& exception) {
                ROS_ERROR("%s", exception.what());
                success = false;
            }
        }));
    }
    // Terminate both executions before continuing.
    for (auto& el : controlThreads) {
        el.join();
    }
    return success;
}

//! Opens the grippers to a given width.
bool M2A::DualArm::RealRobot::openGripper(
    ContextManager& contextManager, const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths)
{
    bool success = true;
    // Parallel multi-threaded execution of the gripper opening.
    std::vector<std::thread> controlThreads;
    controlThreads.reserve(NUM_OF_ROBOTS);
    for (size_t robID = 0; robID < NUM_OF_ROBOTS; ++robID) {
        controlThreads.emplace_back(std::thread([this, &widths, robID, &success]() {
            if (widths.at(robID).has_value()) {
                if (!m_grippers.at(robID).move(widths.at(robID).value(), 0.01)) {
                    success = false;
                    ROS_ERROR_STREAM(
                        "Opening the gripper of robot " << toString(static_cast<Robot>(robID)) << " failed!");
                }
            }
        }));
    }
    // Terminate both executions before continuing.
    for (auto& el : controlThreads) {
        el.join();
    }
    contextManager.setGripperState({ m_grippers.at(0).readOnce().width, m_grippers.at(1).readOnce().width });
    return success;
}

//! Grasps objects with the grippers.
bool M2A::DualArm::RealRobot::grasp(
    ContextManager& contextManager, const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths, double epsilon)
{
    bool success = true;
    // Parallel multi-threaded execution of the grasp.
    std::vector<std::thread> controlThreads;
    controlThreads.reserve(NUM_OF_ROBOTS);
    for (size_t robID = 0; robID < NUM_OF_ROBOTS; ++robID) {
        controlThreads.emplace_back(std::thread([this, &widths, &epsilon, robID, &success]() {
            if (widths.at(robID).has_value()) {
                if (!m_grippers.at(robID).grasp(widths.at(robID).value(), 0.01, 10, epsilon, epsilon)) {
                    success = false;
                    ROS_ERROR_STREAM("Grasping with robot " << toString(static_cast<Robot>(robID)) << " failed!");
                }
            }
        }));
    }
    // Terminate both executions before continuing.
    for (auto& el : controlThreads) {
        el.join();
    }
    contextManager.setGripperState({ m_grippers.at(0).readOnce().width, m_grippers.at(1).readOnce().width });
    return success;
}

//! Load the FRANKA EMIKA-provided robot model.
franka_hw::Model M2A::DualArm::RealRobot::loadModel() { return franka_hw::Model(m_robots.at(0).loadModel()); }
