/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/ContextManager.hpp"
#include "dual_arm/motion_planner/MotionPlanner.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include <franka_hw/model_base.h>
#include <future>
#include <memory>
#include <moveit/robot_model/robot_model.h>
#include <thread>
#include <vector>

namespace M2A::DualArm {
//! Wrapper class that, given a high-level task, computes a corresponding low-level control for the manipulators.
/*!
 * The MotionFramework combines the MotionPlanners (PathPlanner, PathPostProcessor, TrajectoryPlanner and
 * ControlPlanner) with the real world planning Context, i.e. the Context managed by the ContextManager (note, that
 * each MotionPlanner stores a copy of the planning Context as a snapshot).
 * The MotionFramework provides the plan() interface that computes the low-level control for the two manipulators based
 * on to given waypoints for the robots/the objects or an assembly task.
 *
 * The general steps of the MotionFramework are the following:
 *  1. A PathPlanner plans a Path based the given task. Thereby, the PathPlanner provides the three basic interfaces to
 *     the user:
 *          * plan(coordTaskJS)
 *          * plan(coordTaskTS)
 *          * plan(coopTask)
 *     See PathPlanner for details.
 *  2. A PathPostProcessor adapts the Path by e.g. moving the intermediate waypoints.
 *  3. Based on the post-processed Path, a TrajectoryPlanner plans a Trajectory.
 *  4. Based on the Trajectory, a ControlPlanner plans a Control/adapts the trajectory (ToDo) for the two arms e.g.
 *     using fixed path coordination.
 *  5. A MotionController evaluates the Controls in the control cycles of the robots.
 *
 * Thus, there a five main components involved in the planning pipeline. A  PathPlanner, a PathPostProcessor, a
 * TrajectoryPlanner, a ControlPlanner and a Controller. For each of these components there are different implemented
 * approaches using different methodologies (see class descriptions).
 *
 * The three main interfaces between the above mentioned three components of the planning pipeline are:
 *  1. Path: ToDo
 *  2. Trajectory: ToDo
 *  3. Control: ToDo
 */
class MotionFramework {
public:
    //! Constructor.
    /*!
     * @param frankaModel Dynamic kinematic model of the robot provided by FRANKA FCI or Gazebo.
     * @param robotModels MoveIt! robot models used for the EnvironmentModelContainers and the RobotModelContainers.
     */
    explicit MotionFramework(
        franka_hw::ModelBase&& frankaModel, const std::vector<robot_model::RobotModelPtr>& robotModels);

    //! Plan for a given task.
    /*!
     * Triggers all \ref m_motionPlanners to plan for a given task. Waits until the first planner finishes
     * and cancels the planning pipeline of the other still running threads.
     *
     * @tparam T Task type, i.e. either coordTaskJS, coordTaskTS or coopTask (see PathPlanner for details).
     * @param task Waypoints that define the task.
     * @return Index of the successful motion planner; empty in case all planner failed.
     */
    template <typename T> std::optional<int> plan(const T& waypoints);

    //! Non-const getter, i.e. setter, for \ref m_contextManager.
    /*!
     * Used to e.g. add objects to the environment or set sensor data.
     *
     * @return Non-const reference to the \ref m_contextManager.
     */
    ContextManager& setContextManager();

    //! Getter for \ref m_contextManager.
    /*!
     * Used to access sensor data etc.
     *
     * @return Const reference to the \ref m_contextManager.
     */
    const ContextManager& getContextManager() const;

    //! Getter for the active motion controller.
    /*!
     * E.g. higher level applications need to access the overloaded () operator of the motion controllers to trigger
     * plan execution.
     *
     * \param [in] index Index of the \ref m_motionPlanner whose controller needs to be accessed.
     */
    const std::unique_ptr<MotionController>& getMotionController(unsigned int index) const;

private:
    //! Planning context.
    ContextManager m_contextManager;

    //! Container with all motion planners that run in parallel.
    /*!
     * Each element of the container represents a separate motion planner. They are stored within an std::array
     * container of unique_ptr as their number is known at compile time but there is no default constructor for the
     * MotionPlanner.
     */
    std::array<std::unique_ptr<MotionPlanner>, NUM_OF_PLANNERS> m_motionPlanners;
};
} // namespace M2A::DualArm

//! Plan for a given task.
template <typename T> std::optional<int> M2A::DualArm::MotionFramework::plan(const T& waypoints)
{
    // Flag to cancel running threads in case there is already a valid solution.
    std::atomic<bool> cancelThread = false;
    // Data type to handle the results of the planning threads.
    struct PlanningResult {
        std::future<bool> m_storage; // Future to store the result of the planning thread.
        bool m_read{ false }; // Was the future already read out?
        bool m_success{ false }; // Was the planning successful?
    };
    std::vector<PlanningResult> plannerResults{ m_motionPlanners.size() };
    // Callable to print the result of motion planners.
    auto printResults = [planners = &m_motionPlanners](const std::vector<PlanningResult>& results) {
        for (const auto* it = planners->begin(); it != planners->end(); ++it) {
            int index = it - planners->begin();
            ROS_INFO_STREAM("\nMotionFramework.hpp: Planning results for "
                << it->get()->m_name << "\n\tFuture read (Thread finished): " << std::boolalpha
                << results.at(index).m_read << "\n\tPlanning successful: " << std::boolalpha
                << results.at(index).m_success);
        }
    };
    // Start all motion planners.
    for (const auto* it = m_motionPlanners.begin(); it != m_motionPlanners.end(); ++it) {
        int index = it - m_motionPlanners.begin();
        plannerResults.at(index).m_storage = std::async(std::launch::async, &MotionPlanner::plan<decltype(waypoints)>,
            it->get(), std::ref(waypoints), std::ref(cancelThread));
    }
    // Wait while no planner found a solution yet and at least one is still planning.
    ROS_WARN("MotionFramework.hpp: Waiting for motion planners to finish...");
    while (std::none_of(plannerResults.begin(), plannerResults.end(), [](const PlanningResult& result) {
        return result.m_success;
    }) && std::any_of(plannerResults.begin(), plannerResults.end(), [](const PlanningResult& result) {
        return !result.m_read;
    })) {
        // In case the future was not read out yet and is ready, read it out and store its result.
        std::for_each(plannerResults.begin(), plannerResults.end(), [](PlanningResult& result) {
            if ((!result.m_read)
                && (result.m_storage.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)) {
                result.m_success = result.m_storage.get();
                result.m_read = true;
            }
        });
    }
    // If there was a successful planner, stop the others.
    cancelThread = true;
    auto itToSuccessfulPlanner = find_if(
        plannerResults.begin(), plannerResults.end(), [](const PlanningResult& result) { return result.m_success; });
    if (itToSuccessfulPlanner != plannerResults.end()) {
        int index = itToSuccessfulPlanner - plannerResults.begin();
        ROS_INFO_STREAM("MotionFramework.hpp: Planner " << m_motionPlanners.at(index).get()->m_name
                                                        << " finished. Cancelling other planners.");
        while (!std::all_of(
            plannerResults.begin(), plannerResults.end(), [](const PlanningResult& result) { return result.m_read; })) {
            ROS_WARN("MotionFramework.hpp: Waiting for termination of other motion planners...");
            std::for_each(plannerResults.begin(), plannerResults.end(), [](PlanningResult& result) {
                if ((!result.m_read)
                    && (result.m_storage.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)) {
                    result.m_success = result.m_storage.get();
                    result.m_read = true;
                }
            });
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        // printResults(plannerResults);
        return std::optional<int>{ index };
    }
    // printResults(plannerResults);
    return std::nullopt;
}
