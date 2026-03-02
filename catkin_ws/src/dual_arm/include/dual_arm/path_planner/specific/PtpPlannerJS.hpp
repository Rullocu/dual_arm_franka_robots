/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/utils/ContextConsumer.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <memory>
#include <vector>

namespace M2A::DualArm {
//! Path planner acting in joint space that checks direct connection between the provided waypoints.
/*!
 * @tparam N Size of the configuration space (e.g. 14 for a dual arm planning setup with two FRANKA EMIKA robots).
 */
template <size_t N> class PtpPlannerJS final : public ContextConsumer {
public:
    //! Specialized constructor.
    /*!
     * @param context Context used for planning.
     * @param robot Robot for which the path planner should plan paths.
     */
    explicit PtpPlannerJS(const Context& context, const Robot& robot);

    //! Virtual destructor.
    ~PtpPlannerJS() final = default;

    //! Plan in configuration space.
    /*!
     * @param waypoints Configuration space waypoints to plan through.
     * @return Path through the given waypoints.
     */
    std::vector<Eigen::Matrix<double, N, 1>> plan(const std::vector<Eigen::Matrix<double, N, 1>>& waypoints) const;

    //! Get the name of the path planner.
    std::string getName() const { return "PtpPlannerJS"; }

private:
    //! Robot for which the path planner plans for.
    const Robot m_robot;
};
} // namespace M2A::DualArm

//! Specialized constructor.
template <size_t N>
M2A::DualArm::PtpPlannerJS<N>::PtpPlannerJS(const Context& context, const Robot& robot)
    : m_robot{ robot }
{
    setContext(context);
}

//! Planning function for a coordinated task in joint space.
template <size_t N>
std::vector<Eigen::Matrix<double, N, 1>> M2A::DualArm::PtpPlannerJS<N>::plan(
    const std::vector<Eigen::Matrix<double, N, 1>>& waypoints) const
{
    // Interpolate the line from start position through the waypoints and check for collisions.
    Eigen::Matrix<double, N, 1> initialConfiguration{ Eigen::Matrix<double, N, 1>::Zero() };
    if constexpr (N == 7) {
        initialConfiguration << getContext()->getRobotDataContainer().getQ(m_robot);
    } else {
        initialConfiguration << getContext()->getRobotDataContainer().getQ(Robot::first),
            getContext()->getRobotDataContainer().getQ(Robot::second);
    }
    Eigen::Matrix<double, N, 1> currentConfiguration = initialConfiguration;
    for (const auto& waypoint : waypoints) {
        unsigned int numberOfWaypoints = std::floor(
            (waypoint - currentConfiguration).norm() / PlannerConfig::get().m_maxCollFreeConfigSpaceDistance);
        for (int ii = 1; ii < numberOfWaypoints + 1; ++ii) {
            // Interpolate the joint waypoints from start to end and check collisions.
            Eigen::Matrix<double, N, 1> currentJointAngles = currentConfiguration
                + ii * (waypoint - currentConfiguration) / static_cast<double>(numberOfWaypoints);
            // Check collisions of the robots ignoring the other robot.
            bool isValid{ false };
            if constexpr (N == 7) {
                isValid = getContext()->getEnvironmentModelContainer().isValid(m_robot, currentJointAngles);
            } else {
                isValid = getContext()->getEnvironmentModelContainer().isValid(
                    { currentJointAngles.template block<7, 1>(0, 0), currentJointAngles.template block<7, 1>(7, 0) });
            }
            if (!isValid) {
                ROS_ERROR_STREAM("PtpPlannerJS.hpp: During the interpolation of the straight line a collision was "
                                 "detected for robot "
                    << toString(m_robot) << ". Planning failed!");
                return {};
            }
        }
        currentConfiguration = waypoint;
    }
    // In case all motion are valid, add the waypoints.
    std::vector<Eigen::Matrix<double, N, 1>> path;
    path.reserve(waypoints.size() + 1);
    path.emplace_back(initialConfiguration);
    path.insert(path.end(), waypoints.begin(), waypoints.end());
    return path;
}
