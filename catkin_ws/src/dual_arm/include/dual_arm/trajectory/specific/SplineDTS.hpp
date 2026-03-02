/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/trajectory/TrajectoryContTS.hpp"
#include <broccoli/curve/splines/PolynomialSpline.hpp>
#include <broccoli/curve/trajectories/PolynomialTrajectory.hpp>
#include <broccoli/curve/trajectories/QuaternionBSplineTrajectory.hpp>

namespace M2A::DualArm {
//! Spline interpolation between waypoints in task space computed with a decentralized approach.
/*!
 * Note that planning in task space is always decentralized.
 *
 * @tparam N Order of polynomial interpolation method (e.g. quintic - 5, cubic - 3).
 */
template <size_t N> class SplineDTS final : public TrajectoryContTS {
public:
    //! Virtual destructor.
    ~SplineDTS() override = default;

    //! Check the trajectory validity using the robot and environment model of a defined context.
    /*!
     * @copydetails Trajectory::isValid(const Context& context) const.
     */
    bool isValid(const Context& context) const final;

    //! Evaluation of the trajectory that returns the reference task space signals.
    /*!
     * @copydetails TrajectoryContTS::evaluate(const Robot& robot, double time).
     */
    std::optional<std::tuple<Eigen::Isometry3d, Eigen::Matrix<double, 6, 1>, Eigen::Matrix<double, 6, 1>>> evaluate(
        const Robot& robot, double time) const final;

    //! Get the duration of the underlying trajectories.
    /*!
     * @copydetails TrajectoryContTS::getDuration(const Robot& robot) const.
     */
    double getDuration(const Robot& robot) const final;

    //! Checks whether the trajectory is finished with execution.
    /*!
     * @copydetails Trajectory::isFinished() const.
     */
    bool isFinished(const Robot& robot, double time) const final;

    //! Time parametrized flange trajectories for translation.
    /*!
     * A polynomial is used to get smooth trajectories and the ability to determine position, velocity and acceleration
     * at the waypoints. In contrast to \ref m_rotation, the waypoints are reached exactly. The trajectories
     * for each robot are optional as they might not exist for a single motion.
     */
    std::array<std::optional<broccoli::curve::PolynomialTrajectory<N, 3>>, NUM_OF_ROBOTS> m_translation;

    //! Time parametrized flange trajectories for rotation.
    /*!
     * The trajectory generated via the Quaternion B-Spline method is smooth up to the acceleration. The waypoints are
     * NOT reached, only approximately. The trajectories for each robot are optional as they might not exist for a
     * single motion.
     */
    std::array<std::optional<broccoli::curve::QuaternionBSplineTrajectory<broccoli::curve::PolynomialSpline<N>, 3>>,
        NUM_OF_ROBOTS>
        m_rotation;
};
} // namespace M2A::DualArm

//! Evaluation of the trajectory that returns the reference joint signals.
template <size_t N>
std::optional<std::tuple<Eigen::Isometry3d, Eigen::Matrix<double, 6, 1>, Eigen::Matrix<double, 6, 1>>>
M2A::DualArm::SplineDTS<N>::evaluate(const Robot& robot, double time) const
{
    // Check if there is an underlying trajectory.
    if (!m_translation.at(robot).has_value() || !m_rotation.at(robot).has_value()) {
        return std::nullopt;
    }
    // Combine rotation and translation.
    Eigen::Isometry3d pose
        = posRot2mat(Eigen::Map<Eigen::Matrix<double, 3, 1>>(m_translation.at(robot).value().evaluate(time, 0).data()),
            m_rotation.at(robot).value().evaluate(time));
    Eigen::Matrix<double, 6, 1> velocity{ Eigen::Matrix<double, 6, 1>::Zero() };
    velocity.head(3)
        = Eigen::Map<Eigen::Matrix<double, 3, 1>>(m_translation.at(robot).value().evaluate(time, 1).data());
    velocity.tail(3) = m_rotation.at(robot).value().evaluateAngularVelocity(time);
    Eigen::Matrix<double, 6, 1> acceleration{ Eigen::Matrix<double, 6, 1>::Zero() };
    acceleration.head(3)
        = Eigen::Map<Eigen::Matrix<double, 3, 1>>(m_translation.at(robot).value().evaluate(time, 2).data());
    acceleration.tail(3) = m_rotation.at(robot).value().evaluateAngularAcceleration(time);
    return { { pose, velocity, acceleration } };
}

//! Check the trajectory validity using the robot and environment model of a defined context.
template <size_t N> bool M2A::DualArm::SplineDTS<N>::isValid(const Context& context) const
{
    // Go through the trajectory for each robot and ignore collisions with the other robot.
    for (size_t robot = 0; robot < NUM_OF_ROBOTS; ++robot) {
        if (!m_translation.at(robot).has_value()) {
            // Single Motion. Continue with next robot.
            continue;
        }
        for (double time = 0.0; time < m_translation.at(robot).value().m_duration; time += 0.05) {
            auto [w, wDot, wDDot] = evaluate(static_cast<Robot>(robot), time).value();
            if (!context.getEnvironmentModelContainer().isValid(
                    static_cast<Robot>(robot), w, context.getRobotModelContainer())) {
                ROS_ERROR("SplineDTS.hpp: Invalid trajectory state.");
                return false;
            }
        }
    }
    return true;
}

//! Get the duration of the underlying trajectories.
template <size_t N> double M2A::DualArm::SplineDTS<N>::getDuration(const Robot& robot) const
{
    // Rotational trajectory could also be used instead.
    if (!m_translation.at(robot).has_value()) {
        return 0.0;
    }
    return m_translation.at(robot).value().m_duration;
}

//! Checks whether the trajectory is finished with execution.
template <size_t N> bool M2A::DualArm::SplineDTS<N>::isFinished(const Robot& robot, double time) const
{
    // Rotational trajectory could also be used instead.
    return time > m_translation.at(robot).value().m_duration;
}
