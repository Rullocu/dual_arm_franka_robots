/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/controller/specific/SimpleControllerJS.hpp"
#include "dual_arm/context/container/LoggingDataContainer.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <stdexcept>

//! Overloaded () operator to evaluate the underlying trajectory on the real robot.
std::variant<franka::JointVelocities, franka::Torques> M2A::DualArm::SimpleControllerJS::operator()(
    const Robot& robot, const franka::RobotState& robotState, franka::Duration period)
{
    if (!m_trajectory) {
        throw std::runtime_error("SimpleControllerJS.cpp: Trajectory needs to be set before evaluating it!");
    }
    m_evaluationTimes.at(robot) += period.toSec();
    auto referenceSignals = m_trajectory->evaluate(robot, m_evaluationTimes.at(robot));
    franka::JointVelocities output(eigen2stdArray(Eigen::Matrix<double, 7, 1>::Zero()));
    if (!referenceSignals.has_value()) {
        output.motion_finished = true;
        return output;
    }
    auto [pos, vel, acc] = referenceSignals.value();
    // Log the robot state and commanded values.
    getContextManagerNonConst()->setRobotState(
        robot, robotState, getContextManager()->getContext().getRobotModelContainer().getFrankaModel());
    // Command output.
    output.dq
        = eigen2stdArray(vel + PlannerConfig::get().m_gainDriftCompensation * (pos - getContextManager()->getContext().getRobotDataContainer().getQ(robot)));
    output.motion_finished = m_trajectory->isFinished(robot, m_evaluationTimes.at(robot));
    return output;
}

//! Overloaded () operator to evaluate the underlying trajectory during simulation.
std::tuple<Eigen::Matrix<double, 7, 1>, bool> M2A::DualArm::SimpleControllerJS::operator()(
    const Robot& robot, const moveit::core::RobotState& robotState, double period)
{
    if (!m_trajectory) {
        throw std::runtime_error("SimpleControllerJS.cpp: Trajectory needs to be set before evaluating it!");
    }
    m_evaluationTimes.at(robot) += period;
    // Evaluated reference signals.
    auto referenceSignals = m_trajectory->evaluate(robot, m_evaluationTimes.at(robot));
    if (!referenceSignals.has_value()) {
        return { Eigen::Matrix<double, 7, 1>::Zero(), true };
    }
    auto [pos, vel, acc] = referenceSignals.value();
    // Log the robot state and commanded values.
    getContextManagerNonConst()->setRobotState(robot, robotState,
        getContextManager()->getContext().getRobotModelContainer().getFrankaModel(),
        { pos, vel, acc, Eigen::Matrix<double, 7, 1>::Zero() });
    // PD control for test. ToDo: Change this.
    return { vel + 100.0 * (pos - getContextManager()->getContext().getRobotDataContainer().getQ(robot)),
        m_trajectory->isFinished(robot, m_evaluationTimes.at(robot)) };
}

//! Setter for \ref m_trajectory.
bool M2A::DualArm::SimpleControllerJS::setTrajectory(std::unique_ptr<Trajectory>&& trajectory)
{
    // Take ownership from the unique_ptr and down cast the pointer.
    auto* tmp = dynamic_cast<TrajectoryContJS*>(trajectory.release());
    // Check successful down cast.
    if (!tmp) {
        return false;
    }
    // Set the trajectory.
    m_trajectory = std::move(std::unique_ptr<TrajectoryContJS>(tmp));
    m_evaluationTimes = { 0.0, 0.0 };
    return true;
}
