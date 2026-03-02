/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <Eigen/Core>
#include <broccoli/curve/trajectories/PolynomialTrajectory.hpp>
#include <memory>
#include <numeric>
#include <ros/ros.h>

namespace M2A::DualArm {
//! Interpolates given waypoints with splines using <em>broccoli</em>.
/*!
 * @tparam DoF Number of degrees of freedom of the configuration space (e.g. 14 for Dual-Arm FRANKA EMIKA system).
 * @tparam Order Order of polynomial interpolation method (e.g. quintic - 5, cubic - 3).
 */
template <size_t DoF, size_t Order> class SplinePlannerJS {
public:
    //! Interpolation through a given sequence of waypoints.
    /*!
     * @param path Path formulated in joint space.
     * @return Generated trajectory, might be nullptr in case of failure.
     */
    std::optional<broccoli::curve::PolynomialTrajectory<Order, DoF>> plan(
        const std::vector<Eigen::Matrix<double, DoF, 1>>& waypoints) const;

private:
    //! Calculates the time duration for trajectory segments so that the motion is shortest w.r.t. time.
    /*!
     * This approach only works for single Point-To-Point motions based on splines. For motions with
     * several waypoints it becomes more complicated, see TimeOptimalSplineTrajectoryGenerator.
     * The theory is described in Khalil, W. and Dombre, E. “Chapter 13 - Trajectory generation”. In: Modeling,
     * Identification and Control of Robots. The values are taken from Table 13.1.
     *
     * \param [in] waypoints Start and goal waypoint of the PTP motion formulated as std::vector.
     * \return Time duration of the single trajectory segment.
     */
    double calculateTimeOptimalPtpMotion(const std::vector<Eigen::Matrix<double, DoF, 1>>& waypoints) const;

    //! Calculates the time duration for trajectory segments based on an desired average velocity in joint space.
    /*!
     * \param [in] waypoints Waypoints in joint space.
     * \return Container with the durations of the individual trajectory segments.
     */
    std::vector<double> calculateAverageVelocityDurations(
        const std::vector<Eigen::Matrix<double, DoF, 1>>& waypoints) const;

    //! Helper function to set the joint boundary conditions for a smooth trajectory.
    /*!
     * This functions sets the correct boundary conditions:
     *  * For quintic spline interpolation the boundary conditions are set to zero velocity and zero acceleration at
     *  the beginning and at the end.
     *  * For cubic spline interpolation the boundary conditions are set to zero acceleration at the beginning and at
     *  the end. Velocities might be non-zero in this case.
     *
     * \param [out] splineParameters Reference to the container with the spline parameters that are used.
     */
    void setJointBoundaryConditions(std::vector<double>& splineParameters) const;
};
} // namespace M2A::DualArm

//! Planning function for a given path.
template <size_t DoF, size_t Order>
std::optional<broccoli::curve::PolynomialTrajectory<Order, DoF>> M2A::DualArm::SplinePlannerJS<DoF, Order>::plan(
    const std::vector<Eigen::Matrix<double, DoF, 1>>& waypoints) const
{
    // Calculate the duration between the waypoints:
    //  - If it's a PTP path, the time optimal spline parametrization will be taken.
    //  - Else, the average joint space velocity will be used to compute the durations.
    int numWaypoints = waypoints.size();
    double duration = 0.0;
    std::vector<double> segmentDurations(numWaypoints - 1); // Duration of each trajectory segment.
    if (numWaypoints == 2) {
        segmentDurations.at(0)
            = std::max(calculateTimeOptimalPtpMotion(waypoints), PlannerConfig::get().m_minSegmentDuration);
    } else {
        segmentDurations = calculateAverageVelocityDurations(waypoints);
    }
    duration = std::accumulate(segmentDurations.begin(), segmentDurations.end(), 0.0);

    // Plan the trajectory.
    broccoli::curve::PolynomialTrajectory<Order, DoF> trajectory;
    trajectory.m_duration = duration;
    std::vector<double> splineParameters(numWaypoints + (Order - 1));
    std::vector<double> splineProportions(numWaypoints - 1);
    for (int joint = 0; joint < DoF; ++joint) {
        // Write the waypoints in the spline parameters.
        for (int waypoint = 0; waypoint < numWaypoints; ++waypoint) {
            splineParameters[waypoint] = waypoints.at(waypoint)(joint);
        }
        setJointBoundaryConditions(splineParameters);
        // Write the durations in the spline proportions.
        for (size_t ii = 0; ii < splineProportions.size(); ++ii) {
            splineProportions.at(ii) = segmentDurations.at(ii) / duration;
        }
        // Calculate trajectory for the different joints.
        broccoli::curve::SplineInterpolationMethod interpolationMethod;
        if (Order == 3) {
            interpolationMethod
                = broccoli::curve::SplineInterpolationMethod::POLYNOMIAL_SMOOTH_CUBIC_SECOND_DERIVATIVES;
        } else if (Order == 5) {
            interpolationMethod
                = broccoli::curve::SplineInterpolationMethod::POLYNOMIAL_SMOOTH_QUINTIC_FIRST_AND_SECOND_DERIVATIVES;
        } else {
            ROS_ERROR("SplinePlannerJS.hpp: Invalid spline order!");
            return std::nullopt;
        }
        if (!trajectory.m_splines[joint].interpolate(splineParameters, &splineProportions, interpolationMethod)) {
            ROS_ERROR("SplinePlannerJS.hpp: Error in joint values interpolation!");
            return std::nullopt;
        }
    }
    return std::make_optional(trajectory);
}

//! Calculates the time duration for trajectory segments so that the motion is shortest w.r.t. time.
template <size_t DoF, size_t Order>
double M2A::DualArm::SplinePlannerJS<DoF, Order>::calculateTimeOptimalPtpMotion(
    const std::vector<Eigen::Matrix<double, DoF, 1>>& waypoints) const
{
    std::array<double, DoF> singleJointMaxTime{ {} };
    for (size_t dof = 0; dof < DoF; ++dof) {
        double absDeltaQ = std::abs(waypoints.at(1)(dof) - waypoints.at(0)(dof));
        double velFactor = (Order == 5) ? (15.0 / 8.0) : (3.0 / 2.0);
        double accFactor = (Order == 5) ? (10.0 / std::sqrt(3.0)) : 6.0;
        double maxVelocityConstraintTime = velFactor * (absDeltaQ / (PlannerConfig::get().m_maxJointVelocity(dof % 7)));
        double maxAccelerationConstraintTime
            = std::sqrt(accFactor * (absDeltaQ / PlannerConfig::get().m_maxJointAcceleration(dof % 7)));
        singleJointMaxTime.at(dof) = std::max(maxVelocityConstraintTime, maxAccelerationConstraintTime);
    }
    return *std::max_element(singleJointMaxTime.begin(), singleJointMaxTime.end());
}

//! Calculates the time duration for trajectory segments based on an desired average velocity in joint space.
template <size_t DoF, size_t Order>
std::vector<double> M2A::DualArm::SplinePlannerJS<DoF, Order>::calculateAverageVelocityDurations(
    const std::vector<Eigen::Matrix<double, DoF, 1>>& waypoints) const
{
    // Duration of each motion trajectory segment.
    std::vector<double> segmentDurations(waypoints.size() - 1);
    // Calculate the duration for each joint and each waypoint motion and take the maximum of all joints for
    // each segment.
    for (auto it = waypoints.begin() + 1; it != waypoints.end(); ++it) {
        std::array<double, DoF> jointDurations{ {} };
        for (size_t dof = 0; dof < DoF; ++dof) {
            jointDurations[dof]
                = std::abs((*it)(dof) - (*(it - 1))(dof)) / (0.3 * PlannerConfig::get().m_maxJointVelocity[0]);
        }
        segmentDurations.at(it - waypoints.begin() - 1)
            = *std::max_element(jointDurations.begin(), jointDurations.end());
    }
    return segmentDurations;
}

//! Helper function to set the joint boundary conditions for a smooth trajectory.
template <size_t DoF, size_t Order>
void M2A::DualArm::SplinePlannerJS<DoF, Order>::setJointBoundaryConditions(std::vector<double>& splineParameters) const
{
    int numOfConstraints = Order - 1;
    for (auto it = splineParameters.end() - numOfConstraints; it != splineParameters.end(); ++it) {
        *it = 0.0;
    }
}
