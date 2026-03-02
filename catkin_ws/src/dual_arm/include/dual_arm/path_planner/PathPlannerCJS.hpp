/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/path/specific/PathCJS.hpp"
#include "dual_arm/path_planner/PathPlanner.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"

namespace M2A::DualArm {
//! Centralized path planner in configuration space.
/*!
 * Only implements coordTaskJS and fails for other tasks. See the detailed documentation of PathPlanner.
 *
 * @tparam T Planner that is used for path planning, e.g. RRTstar planner of OMPL.
 */
template <typename T> class PathPlannerCJS final : public PathPlanner {
public:
    //! Specialized constructor.
    /*!
     * @param context Context used for planning.
     */
    explicit PathPlannerCJS(const Context& context);

    //! Virtual destructor.
    ~PathPlannerCJS() final = default;

    // clang-format off
    //! Planning function for a coordinated task in joint space.
    /*!
     * @copydetails PathPlanner::std::unique_ptr<Path> plan(const std::array<std::vector<Eigen::Matrix<double, 7, 1>>, NUM_OF_ROBOTS>& coordTaskJS) const.
     */
    std::unique_ptr<Path> plan(
        const std::array<std::vector<Eigen::Matrix<double, 7, 1>>, NUM_OF_ROBOTS>& coordTaskJS) const final;
    // clang-format on

protected:
    //! Get name of the path planner.
    /*!
     * Calls the equivalent function of \ref m_planner.
     *
     * @return Planner name used for print outs.
     */
    std::string getName() const final;

private:
    //! Path planner implementing the planning logic.
    T m_planner;
};
} // namespace M2A::DualArm

//! Specialized constructor.
template <typename T>
M2A::DualArm::PathPlannerCJS<T>::PathPlannerCJS(const Context& context)
    : m_planner{ context, Robot::dual }
{
}

//! Planning function for a coordinated task in joint space.
template <typename T>
std::unique_ptr<M2A::DualArm::Path> M2A::DualArm::PathPlannerCJS<T>::plan(
    const std::array<std::vector<Eigen::Matrix<double, 7, 1>>, NUM_OF_ROBOTS>& coordTaskJS) const
{
    if (coordTaskJS.at(0).size() != coordTaskJS.at(1).size()) {
        ROS_WARN("PathPlannerCJS.cpp: Centralized planning does not work with a different number of waypoints for "
                 "both robots.");
        return nullptr;
    }
    // Get the waypoints in the correct format, i.e. as a 14x1 vector.
    const unsigned int numWaypoints = coordTaskJS.at(0).size();
    std::vector<Eigen::Matrix<double, NUM_OF_ROBOTS * 7, 1>> waypoints;
    waypoints.reserve(numWaypoints);
    for (size_t ii = 0; ii < numWaypoints; ++ii) {
        Eigen::Matrix<double, NUM_OF_ROBOTS * 7, 1> waypoint(NUM_OF_ROBOTS * 7);
        waypoint << coordTaskJS.at(0).at(ii), coordTaskJS.at(1).at(ii);
        waypoints.emplace_back(waypoint);
    }
    // Plan the motion.
    std::vector<Eigen::Matrix<double, NUM_OF_ROBOTS * 7, 1>> planningResult = m_planner.plan(waypoints);
    if (planningResult.empty()) {
        ROS_ERROR("PathPlannerCJS.cpp: Path Planning failed.");
        return nullptr;
    }
    // Generate the centralized path in joint space.
    std::unique_ptr<PathCJS> path = std::make_unique<PathCJS>();
    path->m_path = planningResult;
    return std::move(path);
}

//! Get name of the path planner.
template <typename T> std::string M2A::DualArm::PathPlannerCJS<T>::getName() const { return m_planner.getName(); }
