/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/trajectory/TrajectoryCJS.hpp"
#include "dual_arm/trajectory/TrajectoryContJS.hpp"
#include <broccoli/curve/trajectories/PolynomialTrajectory.hpp>

namespace M2A::DualArm {
//! Spline interpolation between waypoints in joint space computed with a centralized approach.
/*!
 * @tparam N Order of polynomial interpolation method (e.g. quintic - 5, cubic - 3).
 */
template <size_t N>
class SplineCJS final : virtual public TrajectoryContJS,
                        virtual public TrajectoryCJS<broccoli::curve::PolynomialTrajectory<N, NUM_OF_ROBOTS * 7>> {
public:
    //! Virtual destructor.
    ~SplineCJS() override = default;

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
     * @copydetails TrajectoryContJS::isFinished(const Robot& robot, double time) const.
     */
    bool isFinished(const Robot& robot, double time) const final;
};
} // namespace M2A::DualArm

//! Check the trajectory validity using the robot and environment model of a defined context.
template <size_t N> bool M2A::DualArm::SplineCJS<N>::isValid(const Context& context) const
{
    // Check the waypoints.
    for (double time = 0.0; time < this->m_trajectory.m_duration; time += 0.05) {
        std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS> configs;
        for (size_t robot = 0; robot < NUM_OF_ROBOTS; ++robot) {
            auto [q, qDot, qDDot] = evaluate(static_cast<Robot>(robot), time).value();
            configs.at(robot) = q;
            // Check joint limits for this time stamp.
            bool lowerLimitReached = ((q - PlannerConfig::get().m_minJointAngleLimit).array() < 0.0).any();
            bool upperLimitReached = ((q - PlannerConfig::get().m_maxJointAngleLimit).array() > 0.0).any();
            if (lowerLimitReached || upperLimitReached) {
                ROS_ERROR("SplineCJS.cpp: The generated trajectory exceeds the robot's joint limits.");
                return false;
            }
        }
        // Check self collision for this time stamp.
        if (!context.getEnvironmentModelContainer().isValid(configs)) {
            ROS_ERROR("SplineCJS.cpp: The generated trajectory is in collision.");
            return false;
        }
    }
    return true;
}

//! Evaluation of the trajectory that returns the reference joint signals.
template <size_t N>
std::optional<std::tuple<Eigen::Matrix<double, 7, 1>, Eigen::Matrix<double, 7, 1>, Eigen::Matrix<double, 7, 1>>>
M2A::DualArm::SplineCJS<N>::evaluate(const Robot& robot, double time) const
{
    // Evaluation of the centralized trajectory.
    std::array<double, NUM_OF_ROBOTS* 7> qDesDualArm = this->m_trajectory.evaluate(time, 0);
    std::array<double, NUM_OF_ROBOTS* 7> qDotDesDualArm = this->m_trajectory.evaluate(time, 1);
    std::array<double, NUM_OF_ROBOTS* 7> qDDotDesDualArm = this->m_trajectory.evaluate(time, 2);
    // Take only the reference values for the robot to be controlled.
    std::array<double, 7> qDes;
    std::copy(qDesDualArm.begin() + robot * 7, qDesDualArm.begin() + robot * 7 + 7, qDes.begin());
    std::array<double, 7> qDotDes;
    std::copy(qDotDesDualArm.begin() + robot * 7, qDotDesDualArm.begin() + robot * 7 + 7, qDotDes.begin());
    std::array<double, 7> qDDotDes;
    std::copy(qDDotDesDualArm.begin() + robot * 7, qDDotDesDualArm.begin() + robot * 7 + 7, qDDotDes.begin());
    return { { Eigen::Map<Eigen::Matrix<double, 7, 1>>(qDes.data()),
        Eigen::Map<Eigen::Matrix<double, 7, 1>>(qDotDes.data()),
        Eigen::Map<Eigen::Matrix<double, 7, 1>>(qDDotDes.data()) } };
}

//! Get the duration of the underlying trajectories.
template <size_t N> double M2A::DualArm::SplineCJS<N>::getDuration(const Robot& robot) const
{
    // A centralized trajectory has the same duration for all robots.
    return this->m_trajectory.m_duration;
}

//! Checks whether the trajectory is finished with execution.
template <size_t N> bool M2A::DualArm::SplineCJS<N>::isFinished(const Robot& robot, double time) const
{
    return time > this->m_trajectory.m_duration;
}
