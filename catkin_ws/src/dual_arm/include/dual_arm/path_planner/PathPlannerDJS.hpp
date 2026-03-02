/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/path/specific/PathDJS.hpp"
#include "dual_arm/path_planner/PathPlanner.hpp"
#include "dual_arm/path_planner/specific/MoveItPlannerJS.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <future>

namespace M2A::DualArm {
//! Decentralized path planner in configuration space.
/*!
 * Only implements coordTaskJS and fails for other tasks. See the detailed documentation of PathPlanner.
 *
 * @tparam T Planner that is used for path planning, e.g. RRTstar planner of OMPL.
 */
template <typename T> class PathPlannerDJS final : public PathPlanner {
public:
    //! Specialized constructor.
    /*!
     * @param context Context used for planning.
     */
    explicit PathPlannerDJS(const Context& context);

    //! Virtual destructor.
    ~PathPlannerDJS() final = default;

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
     * Calls the equivalent function of \ref m_planners.
     *
     * @return Planner name used for print outs.
     */
    std::string getName() const final;

private:
    //! Path planner implementing the planning logic.
    std::array<T, NUM_OF_ROBOTS> m_planners;
};
} // namespace M2A::DualArm

//! Specialized constructor.
template <typename T>
M2A::DualArm::PathPlannerDJS<T>::PathPlannerDJS(const Context& context)
    : m_planners{ T(context, Robot::first), T(context, Robot::second) }
{
}

//! Planning function for a coordinated task in joint space.
template <typename T>
std::unique_ptr<M2A::DualArm::Path> M2A::DualArm::PathPlannerDJS<T>::plan(
    const std::array<std::vector<Eigen::Matrix<double, 7, 1>>, NUM_OF_ROBOTS>& coordTaskJS) const
{
    //    // Option 1: Single Thread.
    //    std::unique_ptr<PathDJS> path = std::make_unique<PathDJS>();
    //    for (size_t rob = 0; rob < NUM_OF_ROBOTS; ++rob) {
    //        // Check for single motion.
    //        if (coordTaskJS.at(rob).empty()) {
    //            path->m_paths.at(rob) = {};
    //            continue;
    //        }
    //        path->m_paths.at(rob) = m_planners.at(rob).plan(coordTaskJS.at(rob));
    //        if (path->m_paths.at(rob).empty()) {
    //            return nullptr;
    //        }
    //    }
    //    return std::move(path);

    // Option 2: Multiple Threads.
    // Note that the planner MoveItPlannerJS is based on MoveIt! and directly uses the PlanningScene. It modifies the
    // PlanningScene such that only collisions for the current robot are considered. However, when using two planners,
    // they both access the same PlanningScene and they would both modify this PlanningScene such that it does not
    // compute collision with the other robot. Thus, both robots would be excluded from collision checks by the two
    // planning threads running in parallel. Therefore, MoveIt!-based planners that directly operate on the
    // PlanningScene can not support multithreaded planning.
    if constexpr (std::is_same_v<M2A::DualArm::MoveItPlannerJS<7>, T>) {
        ROS_WARN("PathPlannerDJS.hpp: The MoveItPlannerJS does not support multi-threaded planning. Using "
                 "single-trheaded planning instead!");
        std::unique_ptr<PathDJS> path = std::make_unique<PathDJS>();
        for (size_t rob = 0; rob < NUM_OF_ROBOTS; ++rob) {
            // Check for single motion.
            if (coordTaskJS.at(rob).empty()) {
                path->m_paths.at(rob) = {};
                continue;
            }
            path->m_paths.at(rob) = m_planners.at(rob).plan(coordTaskJS.at(rob));
            if (path->m_paths.at(rob).empty()) {
                return nullptr;
            }
        }
        return std::move(path);
    }
    // Else: Multithreaded planning.
    struct PlanningResult {
        std::future<std::vector<Eigen::Matrix<double, 7, 1>>> m_storage; // Future with path of the planning thread.
        bool m_read{ false }; // Was the future already read out?
        std::vector<Eigen::Matrix<double, 7, 1>> m_path{}; // What is the solution path?
    };
    std::array<PlanningResult, NUM_OF_ROBOTS> plannerResults;
    // Start all motion planners.
    for (size_t rob = 0; rob < NUM_OF_ROBOTS; ++rob) {
        // Check for single motion.
        if (coordTaskJS.at(rob).empty()) {
            plannerResults.at(rob) = { {}, true, {} };
            continue;
        }
        plannerResults.at(rob).m_storage
            = std::async(std::launch::async, &T::plan, &m_planners.at(rob), std::ref(coordTaskJS.at(rob)));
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
                if (result.m_path.empty()) {
                    planningFailed = true;
                }
                result.m_read = true;
            }
        });
    }
    // Check if planning was successful.
    if (planningFailed) {
        ROS_ERROR("PathPlannerDJS.hpp: Path Planning failed.");
        return nullptr;
    }
    std::unique_ptr<PathDJS> path = std::make_unique<PathDJS>();
    path->m_paths = { plannerResults.at(0).m_path, plannerResults.at(1).m_path };
    return std::move(path);
}

//! Get name of the path planner.
template <typename T> std::string M2A::DualArm::PathPlannerDJS<T>::getName() const
{
    // Both planners are fine to get the name.
    return m_planners.at(0).getName();
}
