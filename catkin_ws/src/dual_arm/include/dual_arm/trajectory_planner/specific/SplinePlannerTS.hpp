/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/path/Path.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include <Eigen/Core>
#include <broccoli/curve/trajectories/PolynomialTrajectory.hpp>
#include <broccoli/curve/trajectories/QuaternionBSplineTrajectory.hpp>
#include <memory>
#include <numeric>
#include <ros/ros.h>

namespace M2A::DualArm {
//! Interpolates a provided task space path with splines using <em>broccoli</em>.
/*!
 * Downcasts the provided path to a PathDTS.
 *
 * @tparam N Order of polynomial interpolation method (e.g. quintic - 5, cubic - 3).
 */
template <size_t N> class SplinePlannerTS {
public:
    //! Planning function for a given path.
    /*!
     * Cast the provided path into a PathDTS and interpolates the waypoints using splines. Plans the trajectories
     * for all robots separately.
     *
     * @param path Path formulated in joint space.
     * @return Generated trajectory, might be nullptr in case of failure.
     */
    std::pair<std::optional<broccoli::curve::PolynomialTrajectory<N, 3>>,
        std::optional<broccoli::curve::QuaternionBSplineTrajectory<broccoli::curve::PolynomialSpline<N>, 3>>>
    plan(const std::vector<Eigen::Vector3d>& trans, const std::vector<Eigen::Quaterniond>& rot) const;

private:
    //! Calculates the time duration for trajectory segments so that the motion is shortest w.r.t. time.
    /*!
     * This approach only works for single Point-To-Point motions based on quintic splines. For motions with
     * several waypoints it becomes more complicated. The theory is described in Khalil, W. and Dombre, E. “Chapter 13 -
     * Trajectory generation”. In: Modeling, Identification and Control of Robots. The values are taken from Table 13.1.
     *
     * The minimum time is currently assumed to be defined by the translational motion only. \ToDo: Fix this!
     *
     * \param [in] path Start and goal waypoint of the PTP motion formulated as a TaskSpacePath.
     * \return Time duration of the single trajectory segment.
     */
    double calculateTimeOptimalPtpMotion(const std::vector<Eigen::Vector3d>& trans) const;

    //! Calculates the time duration for trajectory segments based on an desired average velocity in task space.
    /*!
     * The average time is currently assumed to be defined by the translational motion only. \ToDo: Fix this!
     *
     * \param [in] waypoints Waypoints in task space.
     * \return Container with the durations of the individual trajectory segments.
     */
    std::vector<double> calculateAverageVelocityDurations(const std::vector<Eigen::Vector3d>& trans) const;

    //! Helper function to set the joint boundary conditions for a smooth trajectory.
    /*!
     * This functions sets the correct boundary conditions:
     *  * For quintic spline interpolation the boundary conditions are set to zero velocity and zero acceleration at
     *    the beginning and at the end.
     *  * For cubic spline interpolation the boundary conditions are set to zero acceleration at the beginning and at
     *    the end. Velocities might be non-zero in this case.
     *
     * \param [out] splineParameters Reference to the container with the spline parameters that are used.
     */
    void setBoundaryConditions(std::vector<double>& splineParameters) const;

    //! Helper function to ensure at least four rotational waypoints.
    /*!
     * The type of the rotational trajectory
     * broccoli::curve::QuaternionBSplineTrajectory<broccoli::curve::PolynomialSpline<5>, 3>  is a spline of order
     * three. This is required to ensure continuity of the angular velocities. A spline of order three requires at
     * least four waypoints. This function ensures that there are at least four waypoints:
     *  * In case, there are only two waypoints in the taskSpacePath, i.e. Point-To-Point motion, the start and goal
     *    orientation are both added twice.
     *  * In case, there are only three waypoints in the taskSpacePath, the intermediate waypoint is added twice.
     *  * Else, all waypoints are added once.
     *
     * \param [in] taskSpacePath Task space  path with the rotational waypoints.
     * \return Container with at least four orientation wayopints.
     */
    std::vector<Eigen::Quaterniond, Eigen::aligned_allocator<Eigen::Quaterniond>> getOrientationWaypoints(
        const std::vector<Eigen::Quaterniond>& rotPath) const;
};
} // namespace M2A::DualArm

//! Planning function for a given path.
template <size_t N>
std::pair<std::optional<broccoli::curve::PolynomialTrajectory<N, 3>>,
    std::optional<broccoli::curve::QuaternionBSplineTrajectory<broccoli::curve::PolynomialSpline<N>, 3>>>
M2A::DualArm::SplinePlannerTS<N>::plan(
    const std::vector<Eigen::Vector3d>& trans, const std::vector<Eigen::Quaterniond>& rot) const
{
    // Calculate the duration between the waypoints:
    //  - For a PTP path, the time optimal spline parametrization will be taken.
    //  - Else, the average task space velocity will be used to compute the durations.
    int numWaypoints = trans.size();
    double duration = 0.0;
    std::vector<double> segmentDurations(numWaypoints - 1); // Duration of each trajectory segment.
    if (trans.size() == 2) {
        // Only for Point-To-Point motions possible, not for several waypoints. Currently, the time optimality is
        // assumed to be defined by the translational motion.
        segmentDurations.at(0)
            = std::max(calculateTimeOptimalPtpMotion(trans), PlannerConfig::get().m_minSegmentDuration);
    } else {
        segmentDurations = calculateAverageVelocityDurations(trans);
    }
    duration = std::accumulate(segmentDurations.begin(), segmentDurations.end(), 0.0);

    // Set the interpolation method that will be used both for the interpolation of the translational trajectory and
    // for the parameter spline of the rotational trajectory.
    broccoli::curve::SplineInterpolationMethod interpolationMethod;
    if (N == 3) {
        interpolationMethod = broccoli::curve::SplineInterpolationMethod::POLYNOMIAL_SMOOTH_CUBIC_SECOND_DERIVATIVES;
    } else if (N == 5) {
        interpolationMethod
            = broccoli::curve::SplineInterpolationMethod::POLYNOMIAL_SMOOTH_QUINTIC_FIRST_AND_SECOND_DERIVATIVES;
    } else {
        ROS_ERROR("SplinePlannerTS.hpp: Invalid spline order!");
        return { std::nullopt, std::nullopt };
    }

    // Set the proportion of the spline segments w.r.t. the trajectory durations.
    std::vector<double> splineProportions(numWaypoints - 1);
    for (size_t ii = 0; ii < splineProportions.size(); ++ii) {
        splineProportions.at(ii) = segmentDurations.at(ii) / duration;
    }

    // Calculate the translational part of the trajectory.
    broccoli::curve::PolynomialTrajectory<N, 3> translationalTrajectory;
    translationalTrajectory.m_duration = duration;
    std::vector<double> splineParameters(numWaypoints + N - 1);
    for (int coordinate = 0; coordinate < 3; ++coordinate) {
        // Write the waypoints in the spline parameters.
        for (int waypoint = 0; waypoint < numWaypoints; ++waypoint) {
            splineParameters[waypoint] = trans.at(waypoint)(coordinate);
        }
        setBoundaryConditions(splineParameters);
        // Calculate trajectory for the coordinate.
        if (!translationalTrajectory.m_splines[coordinate].interpolate(
                splineParameters, &splineProportions, interpolationMethod)) {
            ROS_ERROR("SplinePlannerTS.cpp: Error in joint values interpolation!");
            return { std::nullopt, std::nullopt };
        }
    }

    // Calculate the rotational part of the trajectory
    broccoli::curve::QuaternionBSplineTrajectory<broccoli::curve::PolynomialSpline<N>, 3> rotationalTrajectory;
    rotationalTrajectory.m_duration = duration;
    // Parameter Spline from 0 to 1 in equidistant intervals.
    splineParameters.resize(numWaypoints + N - 1);
    for (int ii = 0; ii < numWaypoints; ++ii) {
        splineParameters.at(ii) = static_cast<double>(ii) / static_cast<double>(numWaypoints - 1);
    }
    setBoundaryConditions(splineParameters);
    if (!rotationalTrajectory.m_parameterSpline.interpolate(
            splineParameters, &splineProportions, interpolationMethod)) {
        ROS_ERROR("SplinePlannerTS.hpp: Interpolation of the parameter spline of the rotational trajectory failed.");
        return { std::nullopt, std::nullopt };
    }
    // Quaternion B Spline Interpolation.
    if (!rotationalTrajectory.m_quaternionSpline.interpolate(getOrientationWaypoints(rot), nullptr,
            broccoli::curve::QuaternionSplineInterpolationMethod::BSPLINE_SIMPLE)) {
        ROS_ERROR("SplinePlannerTS.hpp: Error in quaternion spline interpolation!");
        return { std::nullopt, std::nullopt };
    }
    return { { translationalTrajectory }, { rotationalTrajectory } };
}

//! Calculates the time duration for trajectory segments so that the motion is shortest w.r.t. time.
template <size_t N>
double M2A::DualArm::SplinePlannerTS<N>::calculateTimeOptimalPtpMotion(const std::vector<Eigen::Vector3d>& trans) const
{
    double absDeltaX = (trans.at(1) - trans.at(0)).norm();
    double maxVelocityConstraintTime = (15.0 / 8.0) * (absDeltaX / PlannerConfig::get().m_maxTransVelTS);
    double maxAccelerationConstraintTime
        = std::sqrt((10.0 / std::sqrt(3.0)) * (absDeltaX / PlannerConfig::get().m_maxTransAccTS));
    return std::max(maxVelocityConstraintTime, maxAccelerationConstraintTime);
}

//! Calculates the time duration for trajectory segments based on an desired average velocity in joint space.
template <size_t N>
std::vector<double> M2A::DualArm::SplinePlannerTS<N>::calculateAverageVelocityDurations(
    const std::vector<Eigen::Vector3d>& trans) const
{
    // Duration of each motion trajectory segment.
    std::vector<double> segmentDurations(trans.size() - 1);
    // Calculate the duration for each task and each waypoint motion and take the maximum of all joints for
    // each segment.
    for (auto it = trans.begin() + 1; it != trans.end(); ++it) {
        int index = it - trans.begin() - 1;
        segmentDurations.at(index) = std::max((*it - *(it - 1)).norm() / (0.3 * PlannerConfig::get().m_maxTransVelTS),
            PlannerConfig::get().m_minSegmentDuration);
    }
    return segmentDurations;
}

//! Helper function to set the joint boundary conditions for a smooth trajectory.
template <size_t N>
void M2A::DualArm::SplinePlannerTS<N>::setBoundaryConditions(std::vector<double>& splineParameters) const
{
    int numOfConstraints = N - 1;
    for (auto it = splineParameters.end() - numOfConstraints; it != splineParameters.end(); ++it) {
        *it = 0.0;
    }
}

//! Helper function to ensure at least four rotational waypoints.
template <size_t N>
std::vector<Eigen::Quaterniond, Eigen::aligned_allocator<Eigen::Quaterniond>>
M2A::DualArm::SplinePlannerTS<N>::getOrientationWaypoints(const std::vector<Eigen::Quaterniond>& rotPath) const
{
    std::vector<Eigen::Quaterniond, Eigen::aligned_allocator<Eigen::Quaterniond>> waypoints;
    const unsigned int numWaypoints = rotPath.size();
    if (numWaypoints == 2) {
        waypoints.reserve(4);
        Eigen::Quaterniond aux1 = rotPath.front().slerp(1.0 / 3.0, rotPath.back());
        Eigen::Quaterniond aux2 = rotPath.front().slerp(2.0 / 3.0, rotPath.back());
        waypoints.emplace_back(rotPath.front());
        waypoints.emplace_back(aux1);
        waypoints.emplace_back(aux2);
        waypoints.emplace_back(rotPath.back());
    } else if (numWaypoints == 3) {
        waypoints.reserve(4);
        waypoints.emplace_back(rotPath.at(0));
        waypoints.emplace_back(rotPath.at(1));
        waypoints.emplace_back(rotPath.at(1));
        waypoints.emplace_back(rotPath.at(2));
    } else {
        waypoints.reserve(numWaypoints);
        for (const auto& waypoint : rotPath) {
            waypoints.emplace_back(waypoint);
        }
    }
    return waypoints;
}
