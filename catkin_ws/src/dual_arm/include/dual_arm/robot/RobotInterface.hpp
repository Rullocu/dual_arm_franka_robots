/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/ContextManager.hpp"
#include "dual_arm/motion_framework/MotionFramework.hpp"
#include <ros/ros.h>

namespace M2A::DualArm {
//! Abstract base class that defines the required interfaces for a robot.
/*!
 * Both the Gazebo simulation and the real robots e.g. need to move along a planned trajectory.
 */
class RobotInterface {
public:
    //! Virtual Destructor.
    virtual ~RobotInterface() = default;

    //! Executes a motion using a defined motion controller.
    /*!
     * Motions are executed because one of the motion controller has a ready-to-execute trajectory stored. Thus, a
     * motion controller is responsible for executing the motion.
     *
     * @param motionFramework Reference to a MotionFramework that owns the ContextManager and the MotionPlanners.
     * @return Success flag.
     */
    virtual bool move(const MotionFramework& motionFramework, unsigned int plannerIndex) = 0;

    //! Opens the grippers to a given width.
    /*!
     * @param ContextManager Context Manager to set the gripper state.
     * @param widths Width for each of the grippers. No motion is performed, if empty.
     * @return Success flag.
     */
    virtual bool openGripper(
        ContextManager& contextManager, const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths)
        = 0;

    //! Grasps objects with the grippers.
    /*!
     * @param ContextManager Context Manager to set the gripper state.
     * @param widths Expected grasping widths of the objects to grasp in [m]. If empty, no grasp is performed.
     * @param epsilon Tolerated deviation in [m] when the actual grasped width is smaller/larger than the commanded one.
     * @return Success flag.
     */
    virtual bool grasp(
        ContextManager& contextManager, const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths, double epsilon)
        = 0;
};
} // namespace M2A::DualArm
