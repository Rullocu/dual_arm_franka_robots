/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/motion_planner/MotionPlanner.hpp"
#include "dual_arm/controller/specific/AutomaticSupervisoryController.hpp"
#include "dual_arm/controller/specific/CoordinationControllerJS.hpp"
#include "dual_arm/controller/specific/SimpleControllerJS.hpp"
#include "dual_arm/path_planner/PathPlannerCJS.hpp"
#include "dual_arm/path_planner/PathPlannerDJS.hpp"
#include "dual_arm/path_planner/PathPlannerDTS.hpp"
#include "dual_arm/path_planner/specific/MoveItPlannerJS.hpp"
#include "dual_arm/path_planner/specific/OmplPlannerJS.hpp"
#include "dual_arm/path_planner/specific/PtpPlannerJS.hpp"
#include "dual_arm/path_planner/specific/PtpPlannerTS.hpp"
#include "dual_arm/trajectory/specific/SplineCJS.hpp"
#include "dual_arm/trajectory/specific/SplineDJS.hpp"
#include "dual_arm/trajectory/specific/SplineDTS.hpp"
#include "dual_arm/trajectory_planner/TrajectoryPlannerCJS.hpp"
#include "dual_arm/trajectory_planner/TrajectoryPlannerDJS.hpp"
#include "dual_arm/trajectory_planner/TrajectoryPlannerDTS.hpp"
#include "dual_arm/trajectory_planner/specific/SplinePlannerJS.hpp"
#include "dual_arm/trajectory_planner/specific/SplinePlannerTS.hpp"
#include <ompl/geometric/planners/rrt/RRT.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>
#include <ros/console.h>

//! Specialized constructor.
M2A::DualArm::MotionPlanner::MotionPlanner(const MotionPlannerConfig& config, ContextManager& contextManager,
    const robot_model::RobotModelPtr& singleRobotModel, const robot_model::RobotModelPtr& dualRobotModel,
    const robot_model::RobotModelPtr& dualRobotModelEnv)
    : m_refContextManager{ contextManager }
    , m_contextSnapshot{ singleRobotModel, dualRobotModel, dualRobotModelEnv }
    , m_name{ config.m_name }
{
    // Update the newly generated and empty Context of the MotionPlanner with the Context of the main thread that is
    // operating on the robot and which is used to update the context snapshot within this thread.
    m_contextSnapshot.setRobotDataContainer() = m_refContextManager.getContext().getRobotDataContainer();
    m_contextSnapshot.setRobotModelContainer() = m_refContextManager.getContext().getRobotModelContainer();
    m_contextSnapshot.setEnvironmentModelContainer() = m_refContextManager.getContext().getEnvironmentModelContainer();
    // Generate the motion planner, i.e. set the correct path planner. etc.
    setUpPathPlanner(config.m_pathPlanner, m_contextSnapshot);
    m_pathPlanner->setContext(m_contextSnapshot);
    setUpTrajectoryPlanner(config.m_trajectoryPlanner);
    m_trajectoryPlanner->setContext(m_contextSnapshot);
    setUpMotionController(config.m_motionController);
    m_motionController->setContextManager(contextManager);
}

//! Set up the path planner according to the configuration.
void M2A::DualArm::MotionPlanner::setUpPathPlanner(PathPlannerType type, const Context& context)
{
    switch (type) {
    case PathPlannerType::PTP_PLANNER_DJS:
        m_pathPlanner = std::make_unique<PathPlannerDJS<PtpPlannerJS<7>>>(context);
        break;
    case PathPlannerType::MOVEIT_PLANNER_DJS:
        m_pathPlanner = std::make_unique<PathPlannerDJS<MoveItPlannerJS<7>>>(context);
        break;
    case PathPlannerType::MOVEIT_PLANNER_CJS:
        m_pathPlanner = std::make_unique<PathPlannerCJS<MoveItPlannerJS<NUM_OF_ROBOTS * 7>>>(context);
        break;
    case PathPlannerType::PTP_PLANNER_DTS:
        m_pathPlanner = std::make_unique<PathPlannerDTS<PtpPlannerTS>>(context);
        break;
    case PathPlannerType::RRT_DJS:
        m_pathPlanner = std::make_unique<PathPlannerDJS<OmplPlannerJS<ompl::geometric::RRT, 7>>>(context);
        break;
    case PathPlannerType::RRTstar_DJS:
        m_pathPlanner = std::make_unique<PathPlannerDJS<OmplPlannerJS<ompl::geometric::RRTstar, 7>>>(context);
        break;
    case PathPlannerType::PTP_PLANNER_CJS:
        m_pathPlanner = std::make_unique<PathPlannerCJS<PtpPlannerJS<NUM_OF_ROBOTS * 7>>>(context);
        break;
    case PathPlannerType::RRT_CJS:
        m_pathPlanner
            = std::make_unique<PathPlannerCJS<OmplPlannerJS<ompl::geometric::RRT, NUM_OF_ROBOTS * 7>>>(context);
        break;
    case PathPlannerType::RRTstar_CJS:
        m_pathPlanner
            = std::make_unique<PathPlannerCJS<OmplPlannerJS<ompl::geometric::RRTstar, NUM_OF_ROBOTS * 7>>>(context);
        break;
    case PathPlannerType::RRTconnect_DJS:
        m_pathPlanner = std::make_unique<PathPlannerDJS<OmplPlannerJS<ompl::geometric::RRTConnect, 7>>>(context);
        break;
    case PathPlannerType::RRTconnect_CJS:
        m_pathPlanner
            = std::make_unique<PathPlannerCJS<OmplPlannerJS<ompl::geometric::RRTConnect, NUM_OF_ROBOTS * 7>>>(context);
        break;
    case PathPlannerType::NONE:
    default:
        ROS_ERROR("MotionPlanner.cpp: Path planner configuration not yet set or invalid!");
    }
}

//! Set up the trajectory planner according to the configuration.
void M2A::DualArm::MotionPlanner::setUpTrajectoryPlanner(TrajectoryPlannerType type)
{
    switch (type) {
    case TrajectoryPlannerType::CUBIC_SPLINE_DJS: {
        constexpr size_t dof = 7;
        constexpr size_t order = 3;
        m_trajectoryPlanner = std::make_unique<TrajectoryPlannerDJS<SplinePlannerJS<dof, order>, SplineDJS<order>>>();
        break;
    }
    case TrajectoryPlannerType::QUINTIC_SPLINE_DJS: {
        constexpr size_t dof = 7;
        constexpr size_t order = 5;
        m_trajectoryPlanner = std::make_unique<TrajectoryPlannerDJS<SplinePlannerJS<dof, order>, SplineDJS<order>>>();
        break;
    }
    case TrajectoryPlannerType::CUBIC_SPLINE_CJS: {
        constexpr size_t dof = NUM_OF_ROBOTS * 7;
        constexpr size_t order = 3;
        m_trajectoryPlanner = std::make_unique<TrajectoryPlannerCJS<SplinePlannerJS<dof, order>, SplineCJS<order>>>();
        break;
    }
    case TrajectoryPlannerType::QUINTIC_SPLINE_CJS: {
        constexpr size_t dof = NUM_OF_ROBOTS * 7;
        constexpr size_t order = 5;
        m_trajectoryPlanner = std::make_unique<TrajectoryPlannerCJS<SplinePlannerJS<dof, order>, SplineCJS<order>>>();
        break;
    }
    case TrajectoryPlannerType::CUBIC_SPLINE_DTS: {
        constexpr size_t dof = 7;
        constexpr size_t order = 3;
        m_trajectoryPlanner = std::make_unique<TrajectoryPlannerDTS<SplinePlannerTS<order>, SplineDTS<order>>>();
        break;
    }
    case TrajectoryPlannerType::QUINTIC_SPLINE_DTS: {
        constexpr size_t dof = 7;
        constexpr size_t order = 5;
        m_trajectoryPlanner = std::make_unique<TrajectoryPlannerDTS<SplinePlannerTS<order>, SplineDTS<order>>>();
        break;
    }
    case TrajectoryPlannerType::NONE:
    default:
        ROS_ERROR("MotionPlanner.cpp: Trajectory planner configuration not yet set or invalid!");
    }
}

//! Set up the motion controller according to the configuration.
void M2A::DualArm::MotionPlanner::setUpMotionController(MotionControllerType type)
{
    switch (type) {
    case MotionControllerType::SIMPLE_CONTROLLER_JS:
        m_motionController = std::make_unique<SimpleControllerJS>();
        break;
    case MotionControllerType::COORDINATION_CONTROLLER_JS:
        // Choose the interpolation order (linear - 1, cubic - 3, quintic - 5) and the planner type (e.g. RRTstar or
        // RRTConnect) with the template parameters. Do not forget to include the corresponding OMPL header for a
        // planner type.
        m_motionController = std::make_unique<CoordinationControllerJS<5, ompl::geometric::RRTConnect>>();
        break;
    case MotionControllerType::AUTOMATIC_SUPERVISORY_CONTROLLER:
        m_motionController = std::make_unique<AutomaticSupervisoryController>();
        break;
    case MotionControllerType::NONE:
    default:
        ROS_ERROR("MotionPlanner.cpp: Motion controller configuration not yet set or invalid!");
    }
}