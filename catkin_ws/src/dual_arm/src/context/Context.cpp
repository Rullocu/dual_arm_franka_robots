/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/context/Context.hpp"
#include "dual_arm/context/container/PlanningSceneContainer.hpp"
#include "dual_arm/context/container/SSVSceneContainer.hpp"

//! Constructor for the motion planning threads that do not own a dynamic robot model, i.e. a franka_hw::ModelBase.
M2A::DualArm::Context::Context(const robot_model::RobotModelPtr& singleRobotModel,
    const robot_model::RobotModelPtr& dualRobotModel, const robot_model::RobotModelPtr& dualRobotModelEnv)
    : m_robotModelContainer{ singleRobotModel, dualRobotModel }
{
    if (PlannerConfig::get().m_useSSV) {
        m_environmentModelContainer = std::make_unique<SSVSceneContainer>(dualRobotModelEnv);
    } else {
        m_environmentModelContainer = std::make_unique<PlanningSceneContainer>(dualRobotModelEnv);
    }
}

//! Constructor for the main thread that owns the dynamic robot model, i.e. the franka_hw::ModelBase.
M2A::DualArm::Context::Context(franka_hw::ModelBase&& frankaModel, const robot_model::RobotModelPtr& singleRobotModel,
    const robot_model::RobotModelPtr& dualRobotModel, const robot_model::RobotModelPtr& dualRobotModelEnv)
    : m_robotModelContainer{ std::move(frankaModel), singleRobotModel, dualRobotModel }
{
    if (PlannerConfig::get().m_useSSV) {
        m_environmentModelContainer = std::make_unique<SSVSceneContainer>(dualRobotModelEnv);
    } else {
        m_environmentModelContainer = std::make_unique<PlanningSceneContainer>(dualRobotModelEnv);
    }
}

//! Const getter for the container of the gripper state.
const M2A::DualArm::GripperDataContainer& M2A::DualArm::Context::getGripperDataContainer() const
{
    return m_gripperDataContainer;
}

//! Getter of \ref m_robotDataContainer.
const M2A::DualArm::RobotDataContainer& M2A::DualArm::Context::getRobotDataContainer() const
{
    return m_robotDataContainer;
}

//! Getter of \ref m_robotModelContainer.
const M2A::DualArm::RobotModelContainer& M2A::DualArm::Context::getRobotModelContainer() const
{
    return m_robotModelContainer;
}

//! Getter of \ref m_environmentModelContainer.
const M2A::DualArm::EnvironmentModelContainer& M2A::DualArm::Context::getEnvironmentModelContainer() const
{
    return *m_environmentModelContainer;
}

//! Getter of \ref m_loggingDataContainer.
const M2A::DualArm::LoggingDataContainer& M2A::DualArm::Context::getLoggingDataContainer() const
{
    return m_loggingDataContainer;
}

//! Setter  for the container of the gripper state.
M2A::DualArm::GripperDataContainer& M2A::DualArm::Context::setGripperDataContainer() { return m_gripperDataContainer; }

//! Setter of \ref m_robotDataContainer.
M2A::DualArm::RobotDataContainer& M2A::DualArm::Context::setRobotDataContainer() { return m_robotDataContainer; }

//! Setter of \ref m_robotModelContainer.
M2A::DualArm::RobotModelContainer& M2A::DualArm::Context::setRobotModelContainer() { return m_robotModelContainer; }

//! Setter of \ref m_environmentModelContainer.
M2A::DualArm::EnvironmentModelContainer& M2A::DualArm::Context::setEnvironmentModelContainer()
{
    return *m_environmentModelContainer;
}

//! Setter of \ref m_loggingDataContainer.
M2A::DualArm::LoggingDataContainer& M2A::DualArm::Context::setLoggingDataContainer() { return m_loggingDataContainer; }
