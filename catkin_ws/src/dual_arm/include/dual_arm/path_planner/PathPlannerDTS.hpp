/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/path/specific/PathDTS.hpp"
#include "dual_arm/path_planner/PathPlanner.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <future>

namespace M2A::DualArm {
//! Decentralized path planner in task space.
/*!
 * Only implements coordTaskTS and fails for other tasks. See the detailed documentation of PathPlanner.
 *
 * @tparam T Planner that is used for path planning, e.g. PtpPlannerTS.
 */
template <typename T> class PathPlannerDTS final : public PathPlanner {
public:
    //! Specialized constructor.
    /*!
     * @param context Context used for planning.
     */
    explicit PathPlannerDTS(const Context& context);

    //! Virtual destructor.
    ~PathPlannerDTS() final = default;

    // clang-format off
    //! Planning function for a coordinated task in task space.
    /*!
     * @copydetails PathPlanner::std::unique_ptr<Path> plan(const std::array<std::vector<Eigen::Isometry3d>, NUM_OF_ROBOTS>& coordTaskTS) const.
     */
    std::unique_ptr<Path> plan(
            const std::array<std::vector<Eigen::Isometry3d>, NUM_OF_ROBOTS>& coordTaskTS) const final;
    // clang-format on

protected:
    //! Get name of the path planner.
    /*!
     * Calls the equivalent function of \ref m_planners.
     *
     * @return Planner name used for print outs.
     */
    std::string getName() const final;

private:
    //! Path planners implementing the planning logic.
    std::array<T, NUM_OF_ROBOTS> m_planners;
};
} // namespace M2A::DualArm

//! Specialized constructor.
template <typename T>
M2A::DualArm::PathPlannerDTS<T>::PathPlannerDTS(const Context& context)
    : m_planners{ T(context, Robot::first), T(context, Robot::second) }
{
}

//! Planning function for a coordinated task in task space.
template <typename T>
std::unique_ptr<M2A::DualArm::Path> M2A::DualArm::PathPlannerDTS<T>::plan(
    const std::array<std::vector<Eigen::Isometry3d>, NUM_OF_ROBOTS>& coordTaskTS) const
{
    //    // Option 1: Single Thread.
    //    std::unique_ptr<PathDTS> path = std::make_unique<PathDTS>();
    //    for (size_t rob = 0; rob < NUM_OF_ROBOTS; ++rob) {
    //        // Check for single motion.
    //        if (coordTaskTS.at(rob).empty()) {
    //            path->m_translations.at(rob) = {};
    //            path->m_rotations.at(rob) = {};
    //            continue;
    //        }
    //        std::pair<std::vector<Eigen::Vector3d>, std::vector<Eigen::Quaterniond>> planningResult =
    //        m_planners.at(rob).plan(coordTaskTS.at(rob)); if (planningResult.first.empty()) {
    //            return nullptr;
    //        }
    //        path->m_translations.at(rob) = planningResult.first;
    //        path->m_rotations.at(rob) = planningResult.second;
    //    }
    //    return std::move(path);

    // Option 2: Multiple Threads.
    struct PlanningResult {
        // Future with path of the planning thread.
        std::future<std::pair<std::vector<Eigen::Vector3d>, std::vector<Eigen::Quaterniond>>> m_storage;
        // Was the future already read out?
        bool m_read{ false };
        // What is the solution path?
        std::pair<std::vector<Eigen::Vector3d>, std::vector<Eigen::Quaterniond>> m_path = { {}, {} };
    };
    std::array<PlanningResult, NUM_OF_ROBOTS> plannerResults;
    // Start all motion planners.
    for (size_t rob = 0; rob < NUM_OF_ROBOTS; ++rob) {
        // Check for single motion.
        if (coordTaskTS.at(rob).empty()) {
            plannerResults.at(rob) = { {}, true, {} };
            continue;
        }
        plannerResults.at(rob).m_storage
            = std::async(std::launch::async, &T::plan, &m_planners.at(rob), std::ref(coordTaskTS.at(rob)));
    }
    // Wait till asyncs finished.
    bool planningFailed = false;
    while (std::any_of(
        plannerResults.begin(), plannerResults.end(), [](const PlanningResult& result) { return !result.m_read; })) {
        // In case the future was not read out yet and is ready, read it out and store its result.
        std::for_each(plannerResults.begin(), plannerResults.end(), [&planningFailed](PlanningResult& result) {
            if ((!result.m_read)
                && (result.m_storage.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)) {
                result.m_path = result.m_storage.get();
                if (result.m_path.first.empty()) {
                    planningFailed = true;
                }
                result.m_read = true;
            }
        });
    }
    // Check if planning was successful.
    if (planningFailed) {
        ROS_ERROR("PathPlannerDTS.hpp: Path Planning failed.");
        return nullptr;
    }
    std::unique_ptr<PathDTS> path = std::make_unique<PathDTS>();
    path->m_translations = { plannerResults.at(0).m_path.first, plannerResults.at(1).m_path.first };
    path->m_rotations = { plannerResults.at(0).m_path.second, plannerResults.at(1).m_path.second };
    return std::move(path);
}

//! Get name of the path planner.
template <typename T> std::string M2A::DualArm::PathPlannerDTS<T>::getName() const
{
    // Both planners are fine to get the name.
    return m_planners.at(0).getName();
}
