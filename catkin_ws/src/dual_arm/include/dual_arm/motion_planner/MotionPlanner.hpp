/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/ContextManager.hpp"
#include "dual_arm/controller/MotionController.hpp"
#include "dual_arm/controller/MotionControllerType.hpp"
#include "dual_arm/motion_planner/MotionPlannerConfig.hpp"
#include "dual_arm/path/Path.hpp"
#include "dual_arm/path_planner/PathPlanner.hpp"
#include "dual_arm/path_planner/PathPlannerType.hpp"
#include "dual_arm/trajectory/Trajectory.hpp"
#include "dual_arm/trajectory_planner/TrajectoryPlanner.hpp"
#include "dual_arm/trajectory_planner/TrajectoryPlannerType.hpp"
#include <atomic>
#include <moveit/robot_model/robot_model.h>
#include <ros/console.h>
#include <string>

namespace M2A::DualArm {
//! MotionPlanner computing the planning phase in a separate thread than the main application that controls the robots.
/*!
 * The \ref MotionPlanner::plan() function is triggered within an std::async from within the MotionFramework. Several
 * motion planners run in parallel.
 * The Context is used as a snapshot, \ref m_contextSnapshot, so that changes on the Context in the main thread during
 * planning do not interfere.
 * Major components of a MotionPlanner are a PathPlanner, a TrajectoryPlanner and a MotionController. Further
 * several post processing strategies might be used, e.g. for time parameterization. Thereby, both the PathPlanners and
 * the TrajectoryPlanners run in parallel and setup the MotionController with a valid trajectory. The execution of the
 * trajectory using this motion controller is then triggered by higher levels.
 */
class MotionPlanner {
public:
    //! Specialized constructor.
    /*!
     * The \ref m_motionController gets reference to the globally valid ContextManager such that it can update the robot
     * states during trajectory execution. In contrast to that, the \ref m_pathPlanner and \ref m_trajectoryPlanner get
     * a reference "only" to the Context managed by the ContextManager as logging is not required here.
     *
     * \param [in] config Configuration data necessary to set up a motion planner (which global planner? which
     * trajectory generator? etc.).
     * \param [in] contextManager Reference to the globally valid context manager that owns the planning context.
     * \param [in] singleRobotModel RobotModel used to be stored within the RobotModelContainer of the \ref
     * m_contextSnapshot.
     * \param [in] dualRobotModel RobotModel used to be stored within the RobotModelContainer of the \ref
     * m_contextSnapshot.
     * \param [in] dualRobotModelEnv RobotModel used to be stored within the EnvironmentModelContainer of the \ref
     * m_contextSnapshot.
     */
    explicit MotionPlanner(const MotionPlannerConfig& config, ContextManager& contextManager,
        const robot_model::RobotModelPtr& singleRobotModel, const robot_model::RobotModelPtr& dualRobotModel,
        const robot_model::RobotModelPtr& dualRobotModelEnv);

    //! Delete copy constructor.
    MotionPlanner(const MotionPlanner& other) = delete;

    //! Delete copy assignment operator.
    MotionPlanner& operator=(const MotionPlanner& rhs) = delete;

    //! Main planning function including path and trajectory planning.
    /*!
     * Gets triggered from the main thread, i.e. the MotionFramework, via a std::async. It forwards the task to the
     * PathPlanner \ref m_pathPlanner that, based on the provided task, will compute an appropriate Path (see
     * PathPlanner for details).
     *
     * @tparam T Task type, i.e. either coordTaskJS, coordTaskTS or coopTask (see PathPlanner for details).
     * @param task Waypoints that define the task.
     * @param cancel Indicates whether the planning should be cancelled as e.g. another thread might already have found
     * a valid plan.
     * @return Flag indicating a successful and not cancelled planning.
     */
    template <typename T> bool plan(const T& task, const std::atomic<bool>& cancel);

    //! Name of the motion planner used for console output.
    const std::string m_name{ "none" };

    //! Getter for \ref m_motionController.
    /*!
     * Higher level applications need to access the overloaded () operator of the motion controllers to trigger plan
     * execution.
     */
    const std::unique_ptr<MotionController>& getMotionController() const { return m_motionController; }

private:
    //! Set up the path planner according to the configuration.
    /*!
     * @param type PathPlannerType to be initialized.
     * @param context Context used to initialize the path planner. Some path planners need their Context already
     * during initialization, thus before the setContext() call.
     */
    void setUpPathPlanner(PathPlannerType type, const Context& context);

    //! Set up the trajectory planner according to the configuration.
    /*!
     * @param type TrajectoryPlannerType to be initialized.
     */
    void setUpTrajectoryPlanner(TrajectoryPlannerType type);

    //! Set up the motion controller according to the configuration.
    /*!
     * @param type MotionControllerType to be initialized.
     */
    void setUpMotionController(MotionControllerType type);

    //! Reference to the ContextManager that lives in the main application thread.
    /*!
     * The setters of Context are implemented thread safe so that there are no conflicts e.g. with the ContextManger
     * updating the globally valid Context M2A::DualArm::ContextManager::m_context from another thread.
     */
    const ContextManager& m_refContextManager;

    //! Snapshot of planning context used for current planning which does not change during planning so that the
    //! resulting plan is consistent.
    Context m_contextSnapshot;

    //! Path planner.
    std::unique_ptr<PathPlanner> m_pathPlanner;

    //! Trajectory planner.
    std::unique_ptr<TrajectoryPlanner> m_trajectoryPlanner;

    //! Motion controller.
    std::unique_ptr<MotionController> m_motionController;
};
} // namespace M2A::DualArm

//! Main planning function including path and trajectory planning.
template <typename T>
bool M2A::DualArm::MotionPlanner::MotionPlanner::plan(const T& task, const std::atomic<bool>& cancel)
{
    // Update the context snapshots.
    if (m_contextSnapshot.getEnvironmentModelContainer().getVersion()
        != m_refContextManager.getContext().getEnvironmentModelContainer().getVersion()) {
        m_contextSnapshot.setEnvironmentModelContainer()
            = m_refContextManager.getContext().getEnvironmentModelContainer();
    }
    // The robot data is updated every time a new planning is triggered.
    m_contextSnapshot.setRobotDataContainer() = m_refContextManager.getContext().getRobotDataContainer();

    // Path Planning.
    std::unique_ptr<Path> path = m_pathPlanner->plan(task);
    if (!path || cancel) {
        return false;
    }
    ROS_INFO_STREAM(m_name << " finished path planning.");

    //    // Path Post Processing.
    //    for (const auto& el : m_pathPostProcessors) {
    //        if (!el->process(path) || cancel) {
    //            return false;
    //        }
    //    }
    //    ROS_INFO_STREAM(m_name << " finished path post processing.");
    //    // Debugging - Visualize path.
    //    visualizePath(path);

    // Trajectory Planning.
    std::unique_ptr<Trajectory> trajectory = m_trajectoryPlanner->plan(std::move(path));
    if (!trajectory || cancel) {
        return false;
    }
    ROS_INFO_STREAM(m_name << " finished trajectory planning.");
    // Setup motion controller.
    if ((!m_motionController->setTrajectory(std::move(trajectory))) || cancel) {
        return false;
    }
    ROS_INFO_STREAM(m_name << " finished setting up the motion controller.");
    return true;
}
