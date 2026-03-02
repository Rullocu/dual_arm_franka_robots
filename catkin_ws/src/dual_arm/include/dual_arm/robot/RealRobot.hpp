/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/container/GripperDataContainer.hpp"
#include "dual_arm/robot/RobotInterface.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include <array>
#include <franka/gripper.h>
#include <franka/robot.h>
#include <franka_hw/model.h>
#include <franka_hw/model_base.h>
#include <ros/ros.h>
#include <string>

namespace M2A::DualArm {
//! Wrapper for the two FRANKA EMIKA robots.
/*!
 * Implements the RobotInterface required for the sending the commands from the MotionFramework to the real hardware.
 */
class RealRobot : public RobotInterface {
public:
    //! Specialized constructor that connects the RobotInterface two the IPs of the two controllers.
    /*!
     * @param robotInterfaces Hardware interfaces to the robots.
     * @param gripperInterfaces Hardware interfaces to the grippers.
     */
    explicit RealRobot(std::array<franka::Robot, NUM_OF_ROBOTS>&& robotInterfaces,
        std::array<franka::Gripper, NUM_OF_ROBOTS>&& gripperInterfaces);

    //! Virtual Destructor.
    virtual ~RealRobot() = default;

    //! Executes a motion using a defined motion controller.
    /*!
     * @copydetails RobotInterface::move(const MotionFramework& motionFramework, unsigned int plannerIndex).
     */
    bool move(const MotionFramework& motionFramework, unsigned int plannerIndex) override;

    // clang-format off
    //! Opens the grippers to a given width.
    /*!
     * @copydetails RobotInterface::openGripper(ContextManager& contextManager, const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths).
     */
    bool openGripper(ContextManager& contextManager, const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths) override;

    //! Grasps objects with the grippers.
    /*!
     * @copydetails RobotInterface::grasp(ContextManager& contextManager, const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths, double epsilon).
     */
    bool grasp(ContextManager& contextManager, const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths, double epsilon) override;
    // clang-format on

    //! Load the FRANKA EMIKA-provided robot model.
    /*!
     * The robot model is loaded from the first robot. This is randomly chosen and might be changed.
     * The franka::Model class is wrapped by the franka_hw::Model class. This wrapper is derived from the
     * franka_hw::ModelBase and thus allows to implement polymorphism for the models provided in the Gazebo simulation
     * (franka_gazebo::ModelKDL is also derived from franka_hw::ModelBase) and on the real robot.
     *
     * @return Dynamic robot model.
     */
    franka_hw::Model loadModel();

private:
    //! Container that stores the hardware interfaces to the robots.
    std::array<franka::Robot, NUM_OF_ROBOTS> m_robots;

    //! Container that stores the hardware interfaces to the grippers.
    std::array<franka::Gripper, NUM_OF_ROBOTS> m_grippers;
};
} // namespace M2A::DualArm
