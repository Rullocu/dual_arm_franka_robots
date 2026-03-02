/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/environment/StateValidityChecker.hpp"
#include "dual_arm/utils/ContextConsumer.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <memory>
#include <moveit/ompl_interface/parameterization/joint_space/joint_model_state_space.h>
#include <moveit/ompl_interface/parameterization/model_based_state_space.h>
#include <ompl/base/Path.h>
#include <ompl/base/PlannerData.h>
#include <ompl/base/PlannerDataStorage.h>
#include <ompl/base/PlannerTerminationCondition.h>
#include <ompl/base/ProblemDefinition.h>
#include <ompl/base/ScopedState.h>
#include <ompl/base/SpaceInformation.h>
#include <ompl/base/StateSpace.h>
#include <ompl/base/goals/GoalStates.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/PathGeometric.h>
#include <vector>

namespace M2A::DualArm {
//! Plans paths in configuration space with OMPL planners.
/*!
 * This global motion planner is used for planning in joint space. The main part of a OMPL planner is its
 * member \ref m_globalPlanner in which it stores the algorithms for computing waypoints. This class serves as a
 * wrapper for setting up and accessing the general modules of the planner (space information, state validity
 * checker etc.).
 * Though this class is a valid wrapper for all OMPL-based planners, you might want to use the derived
 * OmplMultiQueryPlanners e.g. for PRM for a offline generation of waypoints. The OmplMultiQueryPlanners allows to
 * store the roadmap and reload it.
 *
 * @tparam T Global OMPL-based planner type to be used, e.g. PRM, ORSR_PRM etc.
 * @tparam N Size of the configuration space (e.g. 14 for a dual arm planning setup with two FRANKA EMIKA robots).
 */
template <typename T, size_t N> class OmplPlannerJS final : public ContextConsumer {
public:
    //! Specialized constructor.
    /*!
     * @param context Context used for planning.
     * @param robot Robot for which the path planner should plan paths.
     */
    explicit OmplPlannerJS(const Context& context, const Robot& robot);

    //! Virtual destructor.
    ~OmplPlannerJS() final = default;

    //! Plan in configuration space.
    /*!
     * @param waypoints Configuration space waypoints to plan through.
     * @return Path through the given waypoints.
     */
    std::vector<Eigen::Matrix<double, N, 1>> plan(const std::vector<Eigen::Matrix<double, N, 1>>& waypoints) const;

    //! Get the name of the path planner.
    std::string getName() const { return "OmplPlannerJS"; }

private:
    //! Robot for which the path planner plans for.
    const Robot m_robot;

    //! Representation of a space in which planning can be performed.
    /*!
     * Topology specific sampling, interpolation and distances are defined by OMPL.
     */
    std::shared_ptr<ompl::base::StateSpace> m_stateSpace;

    //! The base class for space information. This contains all the information about the space planning is done in.
    std::shared_ptr<ompl::base::SpaceInformation> m_spaceInformation;

    //! Definition of a problem to be solved.
    /*!
     * Includes the start state(s) for the system and a goal specification. Will contain solutions, if found.
     */
    std::shared_ptr<ompl::base::ProblemDefinition> m_problemDefinition;

    //! OMPL(-based) planner to be used.
    /*!
     * The global planner may use any planner that is a child of ompl::base::Planner. These may be OMPL planners like
     * ompl::geometric::PRM or custom implemented OMPL-based planners like ompl::ORSR_PRM.
     */
    std::shared_ptr<T> m_globalPlanner;
};
} // namespace M2A::DualArm

//! Specialized constructor.
template <typename T, size_t N>
M2A::DualArm::OmplPlannerJS<T, N>::OmplPlannerJS(const Context& context, const Robot& robot)
    : m_robot{ robot }
    , m_stateSpace{ [&]() {
        if constexpr (N == 7) {
            // Get the state space formulation for OMPL, based on the MoveIt! configuration.
            ompl_interface::ModelBasedStateSpaceSpecification moveItStateSpaceSpec{
                context.getRobotModelContainer().getSingleRobotModel(), PlannerConfig::get().m_planningGroupPrefix
            };
            // OMPL operates in configuration space.
            return std::make_shared<ompl_interface::JointModelStateSpace>(moveItStateSpaceSpec);
        } else {
            ompl_interface::ModelBasedStateSpaceSpecification moveItStateSpaceSpec{
                context.getRobotModelContainer().getDualRobotModel(),
                PlannerConfig::get().m_planningGroupPrefix + "_" + toString(Robot::dual)
            };
            return std::make_shared<ompl_interface::JointModelStateSpace>(moveItStateSpaceSpec);
        }
    }() }
    , m_spaceInformation{ std::make_shared<ompl::base::SpaceInformation>(m_stateSpace) }
    , m_problemDefinition{ std::make_shared<ompl::base::ProblemDefinition>(m_spaceInformation) }
    , m_globalPlanner{ std::make_shared<T>(m_spaceInformation) }
{
    // Set a state validity checker for a single robot with the correct robID.
    m_spaceInformation->setStateValidityChecker(
        std::make_shared<StateValidityChecker>(m_robot, m_spaceInformation, context.getEnvironmentModelContainer()));
    // Optional:
    // Set the quality metric that should be used by the planner within the ProblemDefinition. This is necessary so
    // that the global planners will not use the default PathLengthOptimizationObjective but instead the custom one.
    // m_problemDefinition->setOptimizationObjective(ompl::base::OptimizationObjectivePtr(...));
    setContext(context);
}

//! Planning function for a coordinated task in joint space.
template <typename T, size_t N>
std::vector<Eigen::Matrix<double, N, 1>> M2A::DualArm::OmplPlannerJS<T, N>::plan(
    const std::vector<Eigen::Matrix<double, N, 1>>& waypoints) const
{
    // The OMPL-based global planner is not able to solve a motion query that consists of several waypoints.
    if (waypoints.size() > 1) {
        ROS_WARN("OmplPlannerJS.cpp: The OMPL-based global planner is not able to solve a motion query that "
                 "consists of several waypoints.");
        return {};
    }
    m_globalPlanner->clear();
    m_globalPlanner->setProblemDefinition(m_problemDefinition);
    m_globalPlanner->setup();
    // Set start and goal state.
    Eigen::Matrix<double, N, 1> initialConfiguration{ Eigen::Matrix<double, N, 1>::Zero() };
    if constexpr (N == 7) {
        initialConfiguration << getContext()->getRobotDataContainer().getQ(m_robot);
    } else {
        initialConfiguration << getContext()->getRobotDataContainer().getQ(Robot::first),
            getContext()->getRobotDataContainer().getQ(Robot::second);
    }
    ompl::base::ScopedState<> startState = eigen2omplState<N>(m_spaceInformation, initialConfiguration);
    auto goalStates(std::make_shared<ompl::base::GoalStates>(m_spaceInformation));
    ompl::base::ScopedState<> currentGoalState(m_stateSpace);
    for (int ii = 0; ii < N; ++ii) {
        currentGoalState[ii] = waypoints.front()[ii];
    }
    goalStates->addState(currentGoalState);
    m_problemDefinition->clearStartStates();
    m_problemDefinition->clearGoal();
    m_problemDefinition->clearSolutionPaths();
    m_problemDefinition->addStartState(startState);
    m_problemDefinition->setGoal(goalStates);
    // Set up the planner with the planning definition.
    m_globalPlanner->setProblemDefinition(m_problemDefinition);
    // Solve the planning problem.
    if (!m_globalPlanner->ompl::base::Planner::solve(PlannerConfig::get().m_maxPathPlannerTime)) {
        ROS_ERROR("OmplPlannerJS.hpp: Could not find a path.");
        return {};
    }
    // Approximate solutions are treated as error.
    if (m_problemDefinition->hasApproximateSolution()) {
        ROS_ERROR("OmplPlannerJS.hpp: Could only find an approximate solution. Error!");
        return {};
    }
    // Get the solution path.
    ompl::base::PathPtr pathOMPL = m_problemDefinition->getSolutionPath();
    // Convert the solution path into a ompl::geometric::PathGeometric so that the states, i.e. the joint angles
    // can be extracted.
    ompl::geometric::PathGeometric geometricPath(dynamic_cast<const ompl::geometric::PathGeometric&>(*pathOMPL));
    ROS_INFO_STREAM("OmplPlannerJS.hpp: Found a path with " << geometricPath.getStateCount() << " waypoints.");
    // Get the joint waypoints from the path and store them in the plan.
    std::vector<ompl::base::State*>& pathWaypointsOMPL = geometricPath.getStates();
    std::vector<Eigen::Matrix<double, N, 1>> path;
    path.reserve(pathWaypointsOMPL.size());
    for (const auto& el : pathWaypointsOMPL) {
        path.emplace_back(omplState2Eigen<N>(el));
    }
    return path;
}
