/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/trajectory/TrajectoryContJS.hpp"
#include "dual_arm/trajectory/TrajectoryDJS.hpp"
#include <broccoli/curve/trajectories/PolynomialTrajectory.hpp>

namespace M2A::DualArm {
//! Spline interpolation between waypoints in joint space computed with a decentralized approach.
/*!
 * @tparam N Order of polynomial interpolation method (e.g. quintic - 5, cubic - 3).
 */
template <size_t N>
class SplineDJS final : public TrajectoryContJS, public TrajectoryDJS<broccoli::curve::PolynomialTrajectory<N, 7>> {
public:
    //! Virtual destructor.
    ~SplineDJS() override = default;

    //! Check the trajectory validity using the robot and environment model of a defined context.
    /*!
     * @copydetails Trajectory::isValid(const Context& context) const.
     */
    bool isValid(const Context& context) const final;

    //! Evaluation of the trajectory that returns the reference joint signals.
    /*!
     * @copydetails TrajectoryContJS::evaluate(const Robot& robot, double time).
     */
    std::optional<std::tuple<Eigen::Matrix<double, 7, 1>, Eigen::Matrix<double, 7, 1>, Eigen::Matrix<double, 7, 1>>>
    evaluate(const Robot& robot, double time) const final;

    //! Get the duration of the underlying trajectories.
    /*!
     * @copydetails TrajectoryContJS::getDuration(const Robot& robot) const.
     */
    double getDuration(const Robot& robot) const final;

    //! Checks whether the trajectory is finished with execution.
    /*!
     * @copydetails Trajectory::isFinished() const.
     */
    bool isFinished(const Robot& robot, double time) const final;
};
} // namespace M2A::DualArm

//! Check the trajectory validity using the robot and environment model of a defined context.
template <size_t N> bool M2A::DualArm::SplineDJS<N>::isValid(const Context& context) const
{
    // Go through the trajectory for each robot and ignore collisions with the other robot.
    for (size_t robID = 0; robID < NUM_OF_ROBOTS; ++robID) {
        if (!this->m_trajectories.at(robID).has_value()) {
            // Single Motion. Continue with next robot.
            continue;
        }
        for (double time = 0.0; time < this->m_trajectories.at(robID)->m_duration; time += 0.05) {
            auto [q, qDot, qDDot] = evaluate(static_cast<Robot>(robID), time).value();
            // Check joint limits.
            bool lowerLimitReached = ((q - PlannerConfig::get().m_minJointAngleLimit).array() < 0.0).any();
            bool upperLimitReached = ((q - PlannerConfig::get().m_maxJointAngleLimit).array() > 0.0).any();
            if (lowerLimitReached || upperLimitReached) {
                ROS_ERROR("SplineDJS.hpp: The generated trajectory exceeds the robot's joint limits.");
                return false;
            }
            // Check collision.
            if (!context.getEnvironmentModelContainer().isValid(static_cast<Robot>(robID), q)) {
                ROS_ERROR("SplineDJS.hpp: The generated trajectory is in collision.");
                return false;
            }
        }
    }
    return true;
}

//! Evaluation of the trajectory that returns the reference joint signals.
template <size_t N>
std::optional<std::tuple<Eigen::Matrix<double, 7, 1>, Eigen::Matrix<double, 7, 1>, Eigen::Matrix<double, 7, 1>>>
M2A::DualArm::SplineDJS<N>::evaluate(const Robot& robot, double time) const
{
    // Check if there is an underlying trajectory.
    if (!this->m_trajectories.at(robot).has_value()) {
        return std::nullopt;
    }

    return { { Eigen::Map<Eigen::Matrix<double, 7, 1>>(this->m_trajectories.at(robot).value().evaluate(time, 0).data()),
        Eigen::Map<Eigen::Matrix<double, 7, 1>>(this->m_trajectories.at(robot).value().evaluate(time, 1).data()),
        Eigen::Map<Eigen::Matrix<double, 7, 1>>(this->m_trajectories.at(robot).value().evaluate(time, 2).data()) } };
}

//! Get the duration of the underlying trajectories.
template <size_t N> double M2A::DualArm::SplineDJS<N>::getDuration(const Robot& robot) const
{
    if (!this->m_trajectories.at(robot).has_value()) {
        return 0.0;
    }
    return this->m_trajectories.at(robot).value().m_duration;
}

//! Checks whether the trajectory is finished with execution.
template <size_t N> bool M2A::DualArm::SplineDJS<N>::isFinished(const Robot& robot, double time) const
{
    // Check if there is an underlying trajectory. If not, it is treated as finished due to single motion.
    if (!this->m_trajectories.at(robot).has_value()) {
        return true;
    }
    return time > this->m_trajectories.at(robot).value().m_duration;
}
