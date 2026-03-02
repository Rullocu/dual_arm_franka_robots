/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/utils/PlannerConfig.hpp"
#include <array>
#include <atomic>

namespace M2A::DualArm {
//! Context container for the gripper state.
/*!
 * In contrast to the other data containers, the gripper data container does not inherit from the ContextContainer as
 * it is not involved in planning steps.
 */
class GripperDataContainer {
public:
    //! Gripper width.
    /*!
     * atomic-implementation protects the data (Read access of joint state publisher and write access of services in
     * parallel).
     */
    std::array<std::atomic<double>, NUM_OF_ROBOTS> m_gripperWidth{ 0.0, 0.0 };
};

} // namespace M2A::DualArm
