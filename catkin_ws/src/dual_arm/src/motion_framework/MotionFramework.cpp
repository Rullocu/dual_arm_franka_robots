/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/motion_framework/MotionFramework.hpp"

//! Constructor when used for simulation.
M2A::DualArm::MotionFramework::MotionFramework(
    franka_hw::ModelBase&& frankaModel, const std::vector<robot_model::RobotModelPtr>& robotModels)
    : m_contextManager{ std::move(frankaModel), robotModels.at(0), robotModels.at(1), robotModels.at(2) }
{
    for (auto it = PlannerConfig::get().m_motionPlannerConfigurations.begin();
         it != PlannerConfig::get().m_motionPlannerConfigurations.end(); ++it) {
        // For each RobotModelContainer and EnvironmentModelContainer we have generated a separated
        // robot_model::RobotModel and stored within robotModels. The first three were already used for the
        // ContextManager of the main thread.
        int currentIndex = it - PlannerConfig::get().m_motionPlannerConfigurations.begin();
        int indexRobotModelContainerSingleRobot = 3 + 3 * currentIndex;
        int indexRobotModelContainerDualRobot = 4 + 3 * currentIndex;
        int indexEnvironmentModelContainer = 5 + 3 * currentIndex;
        m_motionPlanners.at(currentIndex) = std::make_unique<MotionPlanner>((*it), m_contextManager,
            robotModels.at(indexRobotModelContainerSingleRobot), robotModels.at(indexRobotModelContainerDualRobot),
            robotModels.at(indexEnvironmentModelContainer));
    }
    // Set allowed collision pairs.
    for (const auto& pair : PlannerConfig::get().m_allowedCollisionPairs) {
        m_contextManager.setAllowedCollisionInfo(pair.first, pair.second);
    }
    for (const auto& element : PlannerConfig::get().m_allowedCollisionElement) {
        m_contextManager.setAllowedCollisionInfo(element, "all");
    }
}

//! Non-const getter, i.e. setter, for \ref m_contextManager.
M2A::DualArm::ContextManager& M2A::DualArm::MotionFramework::setContextManager() { return m_contextManager; }

//! Getter for \ref m_contextManager.
const M2A::DualArm::ContextManager& M2A::DualArm::MotionFramework::getContextManager() const
{
    return m_contextManager;
}

//! Getter for the active motion controller.
const std::unique_ptr<M2A::DualArm::MotionController>& M2A::DualArm::MotionFramework::getMotionController(
    unsigned int index) const
{
    return m_motionPlanners.at(index)->getMotionController();
}