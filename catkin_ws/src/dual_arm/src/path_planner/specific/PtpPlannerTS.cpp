/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/path_planner/specific/PtpPlannerTS.hpp"

//! Specialized constructor.
M2A::DualArm::PtpPlannerTS::PtpPlannerTS(const Context& context, const Robot& robot)
    : m_robot{ robot }
{
    setContext(context);
}

//! Planning function for a coordinated task in task space.
std::pair<std::vector<Eigen::Vector3d>, std::vector<Eigen::Quaterniond>> M2A::DualArm::PtpPlannerTS::plan(
    const std::vector<Eigen::Isometry3d>& waypoints) const
{
    // The current robot pose is used as the starting position for planning in task space.
    Eigen::Quaterniond initialOrientation(getContext()->getRobotDataContainer().getWRot(m_robot));
    Eigen::Vector3d initialPosition = getContext()->getRobotDataContainer().getWTrans(m_robot);
    // Convert homogenous transformation matrix to translation and rotation.
    std::vector<std::pair<Eigen::Vector3d, Eigen::Quaterniond>> pathWaypoints;
    pathWaypoints.reserve(waypoints.size());
    for (const auto& el : waypoints) {
        pathWaypoints.emplace_back(mat2posRot(el));
    }
    // Make sure it rotates the shortest path.
    Eigen::Quaterniond currentOrientation = initialOrientation;
    for (auto& waypoint : pathWaypoints) {
        if (currentOrientation.dot(waypoint.second) < 0.0) {
            waypoint.second.coeffs() *= -1.0;
        }
        currentOrientation = waypoint.second;
    }
    // Interpolate the line from start position through the waypoints and check for collisions.
    Eigen::Vector3d currentPosition = initialPosition;
    currentOrientation = initialOrientation;
    for (const auto& waypoint : pathWaypoints) {
        Eigen::Vector3d currentGoalPosition = waypoint.first;
        Eigen::Quaterniond currentGoalOrientation = waypoint.second;
        Eigen::Vector3d normalizedDirectionVector = (currentGoalPosition - currentPosition).normalized();
        const double distance = (currentPosition - currentGoalPosition).norm();
        unsigned int numberOfWaypoints = std::floor(distance / PlannerConfig::get().m_maxCollFreeTaskSpaceDistance);
        for (int ii = 1; ii < numberOfWaypoints + 1; ++ii) {
            // Get the next waypoint.
            Eigen::Vector3d waypointPosition = currentPosition
                + ii * PlannerConfig::get().m_maxCollFreeTaskSpaceDistance * normalizedDirectionVector;
            const double interpolationParameter = (ii * PlannerConfig::get().m_maxCollFreeTaskSpaceDistance) / distance;
            Eigen::Quaterniond waypointRotation(
                currentOrientation.slerp(interpolationParameter, currentGoalOrientation));
            Eigen::Isometry3d homogeneousTransformation = posRot2mat(waypointPosition, waypointRotation);
            // Check collision for this waypoint.
            if (!getContext()->getEnvironmentModelContainer().isValid(
                    m_robot, homogeneousTransformation, getContext()->getRobotModelContainer())) {
                ROS_ERROR("PtpPlannerTS.cpp: During the interpolation of the straight line a collision "
                          "was detected or the IK could not be resolved. Planning failed.");
                return {};
            }
        }
        currentPosition = currentGoalPosition;
        currentOrientation = currentGoalOrientation;
    }
    // In case all motion are valid, add the waypoints.
    std::vector<Eigen::Vector3d> translations(waypoints.size() + 1); // Current translation as additional waypoint.
    std::vector<Eigen::Quaterniond> rotations(waypoints.size() + 1); // Current rotation as additional waypoint.
    translations.front() = initialPosition;
    rotations.front() = initialOrientation;
    for (size_t ii = 0; ii < pathWaypoints.size(); ++ii) {
        translations.at(1 + ii) = pathWaypoints.at(ii).first;
        rotations.at(1 + ii) = pathWaypoints.at(ii).second;
    }
    return { translations, rotations };
}
