/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "broccoli/curve/trajectories/PolynomialTrajectory.hpp"
#include "dual_arm/context/container/LoggingDataContainer.hpp"
#include "dual_arm/controller/MotionController.hpp"
#include "dual_arm/controller/specific/CoordinationControllerJS.hpp"
#include "dual_arm/trajectory/Trajectory.hpp"
#include "dual_arm/trajectory/TrajectoryContJS.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <memory>
#include <ompl/base/PlannerStatus.h>
#include <ompl/base/ProblemDefinition.h>
#include <ompl/base/ScopedState.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/control/SpaceInformation.h>
#include <ompl/geometric/PathGeometric.h>
#include <stdexcept>

namespace M2A::DualArm {
//! A controller that uses Fixed Path Coordination to synchronize the trajectories of the robots.
/*!
 * The ideas follow "Online Motion Planning for Dual Arm Industrial Robots" [Felix Beuke, 2019]. After the Fixed Path
 * Coordination, each trajectory has the same duration.
 *
 * @tparam N Order of the polynomial interpolation in coordination space.
 * @tparam A OMPL planner used for planning in coordination space.
 */
template <size_t N, typename A> class CoordinationControllerJS final : public MotionController {
public:
    //! Virtual destructor.
    ~CoordinationControllerJS() final = default;

    // clang-format off
    //! Overloaded () operator to evaluate the underlying trajectory on the real robot.
    /*!
     * @copydetails MotionController::operator()(const Robot& robot, const franka::RobotState& robotState, franka::Duration period)
     *
     * Evaluates the trajectories at the coordinated time c(t) and applies the coordination:
     *  * Position:     q(t)        =   q(c(t))
     *  * Velocity:     qDot(t)     =   q'(c) x c'(t)
     *  * Acceleration: qDDot(t)    =   q''(c) x c'(t) x c'(t) + q'(c) x c''(t)
     */
    std::variant<franka::JointVelocities, franka::Torques> operator()(
            const Robot& robot, const franka::RobotState& robotState, franka::Duration period) final;
    // clang-format on

    //! Overloaded () operator to evaluate the underlying trajectory during simulation.
    /*!
     * @copydetails MotionController::operator()(const Robot& robot, double period)
     *
     * Evaluates the trajectories at the coordinated time c(t) and applies the coordination:
     *  * Position:     q(t)        =   q(c(t))
     *  * Velocity:     qDot(t)     =   q'(c) x c'(t)
     *  * Acceleration: qDDot(t)    =   q''(c) x c'(t) x c'(t) + q'(c) x c''(t)
     */
    std::tuple<Eigen::Matrix<double, 7, 1>, bool> operator()(
        const Robot& robot, const moveit::core::RobotState& robotState, double period) final;

    //! Setter for \ref m_trajectory.
    /*!
     * @copydetails MotionController::setTrajectory(std::unique_ptr<Trajectory>&& trajectory)
     *
     * Computes the coordination space trajectory \ref m_coordinationSpaceTrajectory.
     */
    bool setTrajectory(std::unique_ptr<Trajectory>&& trajectory) final;

private:
    //! Current evaluation time within the continuous \ref m_trajectory.
    std::array<double, NUM_OF_ROBOTS> m_evaluationTimes;

    //! Underlying TrajectoryContJS trajectory that has to be executed.
    std::unique_ptr<TrajectoryContJS> m_trajectory;

    //! Coordination space trajectory.
    broccoli::curve::PolynomialTrajectory<N, NUM_OF_ROBOTS> m_coordinationSpaceTrajectory;

    //! Planning in coordination space.
    /*!
     * The coordination space composes the trajectory times for all robots. The start state is 0s for each trajectory
     * and the goal state composes the trajectory durations. The OMPL planner that is used is given by the template
     * type A.
     *
     * @return Waypoints in coordination space. Empty if planner fails to find a collision-free path.
     */
    std::vector<Eigen::Matrix<double, NUM_OF_ROBOTS, 1>> planCoordSpace() const;

    //! Interpolation in coordination space.
    /*!
     * Interpolates the given path in coordination space with a polynomial spline interpolation. The order of the
     * interpolation is given by the template parameter N.
     *
     * @param waypoints Waypoints in coordination space that need to be interpolated.
     * @return Success indicator.
     */
    bool interpolateCoordSpace(const std::vector<Eigen::Matrix<double, 2, 1>>& waypoints);
};
} // namespace M2A::DualArm

//! Overloaded () operator to evaluate the underlying trajectory on the real robot.
template <size_t N, typename A>
std::variant<franka::JointVelocities, franka::Torques> M2A::DualArm::CoordinationControllerJS<N, A>::operator()(
    const Robot& robot, const franka::RobotState& robotState, franka::Duration period)
{
    if (!m_trajectory) {
        throw std::runtime_error("CoordinationControllerJS.hpp: Trajectory needs to be set before evaluating it!");
    }
    m_evaluationTimes.at(robot) += period.toSec();
    // Evaluate the coordination space trajectory c(t) at the current real time t.
    auto c = m_coordinationSpaceTrajectory.evaluate(m_evaluationTimes.at(robot), 0);
    auto cDot = m_coordinationSpaceTrajectory.evaluate(m_evaluationTimes.at(robot), 1);
    auto cDDot = m_coordinationSpaceTrajectory.evaluate(m_evaluationTimes.at(robot), 2);
    // Evaluate the robot trajectory q(c(t)) at the coordination time c(t).
    auto referenceSignals = m_trajectory->evaluate(robot, c[robot]);
    franka::JointVelocities output(eigen2stdArray(Eigen::Matrix<double, 7, 1>::Zero()));
    if (!referenceSignals.has_value()) {
        output.motion_finished = true;
        return output;
    }
    auto [pos, vel, acc] = referenceSignals.value();
    // Apply the chain rule for the velocity and the acceleration.
    vel = vel * cDot[robot];
    acc = acc * cDot[robot] * cDot[robot] + vel * cDDot[robot];
    // Log the robot state and commanded values.
    getContextManagerNonConst()->setRobotState(
        robot, robotState, getContextManager()->getContext().getRobotModelContainer().getFrankaModel());
    // Command output.
    output.dq
        = eigen2stdArray(vel + 10.0 * (pos - getContextManager()->getContext().getRobotDataContainer().getQ(robot)));
    output.motion_finished = m_evaluationTimes.at(robot) > m_coordinationSpaceTrajectory.m_duration;
    return output;
}

//! Overloaded () operator to evaluate the underlying trajectory during simulation.
template <size_t N, typename A>
std::tuple<Eigen::Matrix<double, 7, 1>, bool> M2A::DualArm::CoordinationControllerJS<N, A>::operator()(
    const Robot& robot, const moveit::core::RobotState& robotState, double period)
{
    if (!m_trajectory) {
        throw std::runtime_error("CoordinationControllerJS.hpp: Trajectory needs to be set before evaluating it!");
    }
    m_evaluationTimes.at(robot) += period;
    // Evaluate the coordination space trajectory c(t) at the current real time t.
    auto c = m_coordinationSpaceTrajectory.evaluate(m_evaluationTimes.at(robot), 0);
    auto cDot = m_coordinationSpaceTrajectory.evaluate(m_evaluationTimes.at(robot), 1);
    auto cDDot = m_coordinationSpaceTrajectory.evaluate(m_evaluationTimes.at(robot), 2);
    // Evaluate the robot trajectory q(c(t)) at the coordination time c(t).
    auto referenceSignals = m_trajectory->evaluate(robot, c[robot]);
    if (!referenceSignals.has_value()) {
        return { Eigen::Matrix<double, 7, 1>::Zero(), true };
    }
    auto [pos, vel, acc] = referenceSignals.value();
    // Apply the chain rule for the velocity and the acceleration.
    vel = vel * cDot[robot];
    acc = acc * cDot[robot] * cDot[robot] + vel * cDDot[robot];
    // Log the robot state and commanded values.
    getContextManagerNonConst()->setRobotState(robot, robotState,
        getContextManager()->getContext().getRobotModelContainer().getFrankaModel(),
        { pos, vel, acc, Eigen::Matrix<double, 7, 1>::Zero() });
    // PD control for test. ToDo: Change this.
    return { vel + 100.0 * (pos - getContextManager()->getContext().getRobotDataContainer().getQ(robot)),
        m_evaluationTimes.at(robot) > m_coordinationSpaceTrajectory.m_duration };
}

//! Setter for \ref m_trajectory.
template <size_t N, typename A>
bool M2A::DualArm::CoordinationControllerJS<N, A>::setTrajectory(std::unique_ptr<Trajectory>&& trajectory)
{
    // Take ownership from the unique_ptr and down cast the pointer.
    auto* tmp = dynamic_cast<TrajectoryContJS*>(trajectory.release());
    // Check successful down cast.
    if (!tmp) {
        return false;
    }
    // Set the trajectory.
    m_trajectory = std::move(std::unique_ptr<TrajectoryContJS>(tmp));
    m_evaluationTimes = { 0.0, 0.0 };
    // Fixed Path Coordination of the trajectories.
    std::vector<Eigen::Matrix<double, NUM_OF_ROBOTS, 1>> coordSpaceWaypoints = planCoordSpace();
    if (coordSpaceWaypoints.empty()) {
        return false;
    }
    if (!interpolateCoordSpace(coordSpaceWaypoints)) {
        return false;
    }
    return true;
}

//! Planning in coordination space.
template <size_t N, typename A>
std::vector<Eigen::Matrix<double, NUM_OF_ROBOTS, 1>>
M2A::DualArm::CoordinationControllerJS<N, A>::planCoordSpace() const
{
    // If it is a single robot trajectory, i.e. all but one trajectory durations are zero, no coordination is required.
    if ((m_trajectory->getDuration(Robot::first) < std::numeric_limits<double>::epsilon())
        != (m_trajectory->getDuration(Robot::second) < std::numeric_limits<double>::epsilon())) {
        Robot movingRobot = (m_trajectory->getDuration(Robot::first) < std::numeric_limits<double>::epsilon())
            ? Robot::second
            : Robot::first;
        Robot nonMovingRobot = (movingRobot == Robot::first) ? Robot::second : Robot::first;
        for (double time = 0.0; time < m_coordinationSpaceTrajectory.m_duration; time += 0.05) {
            std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS> configs;
            // Moving Robot.
            // Evaluate the coordination space trajectory c(t) at the current real time t.
            auto c = m_coordinationSpaceTrajectory.evaluate(time, 0);
            // Evaluate the robot trajectory q(c(t)) at the coordination time c(t).
            configs.at(movingRobot) = std::get<0>(m_trajectory->evaluate(movingRobot, c[movingRobot]).value());
            // Check joint limits for this time stamp.
            bool lowerLimitReached
                = ((configs.at(movingRobot) - PlannerConfig::get().m_minJointAngleLimit).array() < 0.0).any();
            bool upperLimitReached
                = ((configs.at(movingRobot) - PlannerConfig::get().m_maxJointAngleLimit).array() > 0.0).any();
            if (lowerLimitReached || upperLimitReached) {
                ROS_ERROR("CoordinationControllerJS.hpp: The trajectory exceeds the robot's joint limits.");
                return {};
            }
            // Non moving robot.
            configs.at(movingRobot) = getContextManager()->getContext().getRobotDataContainer().getQ(nonMovingRobot);
            // Check for collisions for this time stamp.
            if (!getContextManager()->getContext().getEnvironmentModelContainer().isValid(configs)) {
                ROS_ERROR("CoordinationControllerJS.hpp: The trajectory is in collision.");
                return {};
            }
        }
        // If there was no collision with the resting robot.
        return { Eigen::Matrix<double, 2, 1>::Zero(),
            (Eigen::Matrix<double, 2, 1>() << m_trajectory->getDuration(Robot::first),
                m_trajectory->getDuration(Robot::second))
                .finished() };
    }

    // Create state space.
    auto coordSpace(std::make_shared<ompl::base::RealVectorStateSpace>(NUM_OF_ROBOTS));
    // Set the bounds for the state space: Start = 0s; Goal = Trajectory_Duration.
    ompl::base::RealVectorBounds bounds(NUM_OF_ROBOTS);
    for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
        bounds.setLow(ii, 0.0);
        bounds.setHigh(ii, m_trajectory->getDuration(static_cast<Robot>(ii)));
    }
    coordSpace->setBounds(bounds);

    // The space information class contains all the information about the space that planning is done in.
    auto spaceInfo = std::make_shared<ompl::base::SpaceInformation>(coordSpace);
    // The State Validity Checker determines whether the two robots are in self collision.
    spaceInfo->setStateValidityChecker([this](const ompl::base::State* state) {
        std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS> configs;
        for (size_t rob = 0; rob < NUM_OF_ROBOTS; ++rob) {
            const double time = state->as<ompl::base::RealVectorStateSpace::StateType>()->values[rob];
            auto referenceValues = this->m_trajectory->evaluate(static_cast<Robot>(rob), time);
            configs.at(rob) = std::get<0>(referenceValues.value());
        }
        return getContextManager()->getContext().getEnvironmentModelContainer().isValid(configs);
    });

    // The problem definition includes the start state(s) for the system and a goal specification and will
    // contain the solutions, if found.
    auto problemDefinition = std::make_shared<ompl::base::ProblemDefinition>(spaceInfo);
    ompl::base::ScopedState<> startState(coordSpace);
    ompl::base::ScopedState<> goalState(coordSpace);
    for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
        startState[ii] = 0.0;
        goalState[ii] = m_trajectory->getDuration(static_cast<Robot>(ii));
    }
    problemDefinition->setStartAndGoalStates(startState, goalState);
    // The optimization objective is to reduce the trajectory duration, i.e. the path length in coordination space.
    problemDefinition->setOptimizationObjective(
        ompl::base::OptimizationObjectivePtr(new ompl::base::PathLengthOptimizationObjective(spaceInfo)));

    // Initialize and set up the planner in coordination space defined by the template type.
    auto coordPlanner = std::make_shared<A>(spaceInfo);
    coordPlanner->setProblemDefinition(problemDefinition);
    coordPlanner->setup();

    // Solve the planning problem.
    ompl::base::PlannerStatus foundPath
        = coordPlanner->ompl::base::Planner::solve(PlannerConfig::get().m_maxPathPlannerTime);
    if (!foundPath) {
        ROS_ERROR("CoordinationControllerJS.hpp: Failed to coordinate the trajectories.");
        return {};
    }
    if (problemDefinition->hasApproximateSolution()) {
        ROS_ERROR("CoordinationControllerJS.hpp: The solution found is only an approximate solution.");
        return {};
    }

    // Extract the collision-free path in coordination space.
    ompl::base::PathPtr path = problemDefinition->getSolutionPath();
    ompl::geometric::PathGeometric geometricPath(dynamic_cast<const ompl::geometric::PathGeometric&>(*path));
    std::vector<ompl::base::State*>& waypoints = geometricPath.getStates();
    std::vector<Eigen::Matrix<double, 2, 1>> coordSpacePath;
    coordSpacePath.reserve(waypoints.size());
    for (auto& el : waypoints) {
        coordSpacePath.push_back(
            (Eigen::Matrix<double, 2, 1>() << el->as<ompl::base::RealVectorStateSpace::StateType>()->values[0],
                el->as<ompl::base::RealVectorStateSpace::StateType>()->values[1])
                .finished());
    }
    return coordSpacePath;
}

//! Interpolation in coordination space.
template <size_t N, typename A>
bool M2A::DualArm::CoordinationControllerJS<N, A>::interpolateCoordSpace(
    const std::vector<Eigen::Matrix<double, 2, 1>>& waypoints)
{
    // Calculate the duration between the waypoints in coordination space. The duration between two coordination space
    // waypoints is the maximum absolute value of the time deltas.
    std::vector<double> segmentDurations(waypoints.size() - 1);
    for (size_t ii = 1; ii < waypoints.size(); ++ii) {
        Eigen::Matrix<double, NUM_OF_ROBOTS, 1> deltaTime = waypoints.at(ii) - waypoints.at(ii - 1);
        segmentDurations.at(ii - 1) = deltaTime.cwiseAbs().maxCoeff();
    }
    // Compute the proportions that each segments make up.
    m_coordinationSpaceTrajectory.m_duration = std::accumulate(segmentDurations.begin(), segmentDurations.end(), 0.0);
    std::vector<double> splineProportions(waypoints.size() - 1);
    for (size_t ii = 0; ii < waypoints.size() - 1; ++ii) {
        splineProportions.at(ii) = segmentDurations.at(ii) / m_coordinationSpaceTrajectory.m_duration;
    }

    std::vector<double> splineParameters(waypoints.size() + (N - 1));
    for (size_t robot = 0; robot < NUM_OF_ROBOTS; ++robot) {
        // The first elements in the spline parameters are given by the waypoints values.
        for (size_t waypoint = 0; waypoint < waypoints.size(); ++waypoint) {
            splineParameters.at(waypoint) = waypoints.at(waypoint)[robot];
        }
        // The last elements in the spline parameters are set to zero (zero velocity/acceleration at start and goal).
        int numOfConstraints = N - 1;
        for (auto it = splineParameters.end() - numOfConstraints; it != splineParameters.end(); ++it) {
            *it = 0.0;
        }
        // Calculate trajectory for the different joints
        broccoli::curve::SplineInterpolationMethod interpolationMethod;
        if (N == 1) {
            interpolationMethod = broccoli::curve::SplineInterpolationMethod::POLYNOMIAL_PIECEWISE_LINEAR;
        } else if (N == 3) {
            interpolationMethod
                = broccoli::curve::SplineInterpolationMethod::POLYNOMIAL_SMOOTH_CUBIC_SECOND_DERIVATIVES;
        } else if (N == 5) {
            interpolationMethod
                = broccoli::curve::SplineInterpolationMethod::POLYNOMIAL_SMOOTH_QUINTIC_FIRST_AND_SECOND_DERIVATIVES;
        } else {
            ROS_ERROR("CoordinationControllerJS.hpp: Invalid spline order!");
            return false;
        }
        // Interpolate the trajectory.
        if (!m_coordinationSpaceTrajectory.m_splines[robot].interpolate(
                splineParameters, &splineProportions, interpolationMethod)) {
            ROS_ERROR("CoordinationControllerJS.hpp: Error in joint values interpolation!");
            return false;
        }
    }
    // Check validity of the generated trajectory, i.e. collisions and joint limit violations.
    for (double time = 0.0; time < m_coordinationSpaceTrajectory.m_duration; time += 0.05) {
        std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS> configs;
        for (size_t robot = 0; robot < NUM_OF_ROBOTS; ++robot) {
            // Evaluate the coordination space trajectory c(t) at the current real time t.
            auto c = m_coordinationSpaceTrajectory.evaluate(time, 0);
            auto cDot = m_coordinationSpaceTrajectory.evaluate(time, 1);
            auto cDDot = m_coordinationSpaceTrajectory.evaluate(time, 2);
            // Evaluate the robot trajectory q(c(t)) at the coordination time c(t).
            auto referenceSignals = m_trajectory->evaluate(static_cast<Robot>(robot), c[robot]);
            // If it is a single motion trajectory, the other robot is at its current configuration.
            Eigen::Matrix<double, 7, 1> q = referenceSignals.has_value()
                ? std::get<0>(referenceSignals.value())
                : getContextManager()->getContext().getRobotDataContainer().getQ(static_cast<Robot>(robot));
            configs.at(robot) = q;
            // Check joint limits for this time stamp.
            bool lowerLimitReached = ((q - PlannerConfig::get().m_minJointAngleLimit).array() < 0.0).any();
            bool upperLimitReached = ((q - PlannerConfig::get().m_maxJointAngleLimit).array() > 0.0).any();
            if (lowerLimitReached || upperLimitReached) {
                ROS_ERROR("CoordinationControllerJS.hpp: The generated trajectory exceeds the robot's joint limits.");
                return false;
            }
        }
        // Check self collision for this time stamp.
        if (!getContextManager()->getContext().getEnvironmentModelContainer().isValid(configs)) {
            ROS_ERROR("CoordinationControllerJS.hpp: The generated trajectory is in collision.");
            return false;
        }
    }
    return true;
}
