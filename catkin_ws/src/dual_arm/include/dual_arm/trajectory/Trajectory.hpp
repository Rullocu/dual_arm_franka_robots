/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/Context.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <array>

namespace M2A::DualArm {
//! Time parametrization of the Path.
/*!
 * The trajectory allows to commute the reference signals. The key characteristics of a Trajectory are:
 *      * It might be formulated in task (TS) or joints space (JS).
 *      * There are continuously formulated trajectories that are evaluated based on the passed time. In contrast to
 *        that, there are discrete trajectories based on potential fields (Cont and Discr).
 *      * There are centralized (C) and decentralized trajectories (D).
 *
 * There are two important phases:
 *      * Trajectory planning with a TrajectoryPlanner
 *      * Trajectory execution with a MotionController
 *
 *
 * 1. The characteristics Cont and Discr are important for trajectory execution but not for trajectory planning. For
 * instance, the SimpleControllerJS can execute a Cont trajectory but no Discr trajectory. However, it does
 * not matter if the trajectory is a C or D trajectory as the interface for trajectory execution is independent of that.
 * The MotionController::setTrajectory(std::unique_ptr<Trajectory>&& trajectory) method will dynamically cast a given
 * trajectory to either a Cont or a Discr trajectory in order to use the corresponding trajectory execution interface.
 * Thereby, the trajectory is at the same time either a C or D trajectory (multiple inheritance, see below).
 *
 * 2. The characteristics C and D are important for trajectory planning but not for trajectory execution. For instance,
 * when planning a D trajectory, one can exploit parallel programming with e.g. TrajectoryPlannerDJS. However, it does
 * not matter if the trajectory to be planned is a Cont or Discr trajectory.
 * The TrajectoryPlanner::plan(std::unique_ptr<Path>&& path) method will return either a trajectory C or D trajectory
 * (which may be at the same time either a Cont or Discr trajectory --> multiple inheritance).
 *
 * 3. The characteristics TS and JS are important both for trajectory execution and trajectory planning.
 *
 * For the above three reasons, the implementation of Trajectory is as follows:
 *                          Trajectory
 *                         /         \
 *            TrajectoryContJS     TrajectoryCJS<typename T>, e.g. T = broccoli::curve::PolynomialTrajectory<Order, DoF>
 *            TrajectoryDiscrJS    TrajectoryDJS<typename T>, e.g. T = broccoli::curve::PolynomialTrajectory<Order, DoF>
 *            TrajectoryConTS      TrajectoryDTS
 *            TrajectoryDiscrTS
 *                        \          /
 *     <a specific user-implemented trajectory,e.g. SplineCJS>
 *
 * Note that the above implementation logic demands a specific trajectory (e.g. SplineCJS) to have multiple
 * inheritances. It inherits the trajectory execution interface of a Discr or Cont trajectory. And further, it inherits
 * the trajectory planning interface, i.e. the members, of a C or D trajectory. Therefore, to sole the underlying
 * diamond problem, we use virtual inheritance. The TrajectoryC/DJS are class templates, as a continuous trajectory
 * might be based on broccoli-spline or some user-defined classes, e.g. a ParabolicBlend class.
 *
 * The TrajectoryPlanner hierarchy is as follows:
 *                      TrajectoryPlanner
 *                             |
 * TrajectoryPlannerCJS<typename PlannerType (USERDEFINED!), typename TrajectoryType>, e.g. <SplinePlannerJS, SplineCJS>
 * TrajectoryPlannerDJS<typename PlannerType (USERDEFINED!), typename TrajectoryType>, e.g. <SplinePlannerJS, SplineCJS>
 *
 * Thus, one always uses either a TrajectoryPlannerCJS or a TrajectoryPlannerDJS to plan trajectories. Which exact
 * user-implemented trajectory planner will be used (e.g. SplinePlannerJS) is defined by the first template argument.
 * The second template argument specifies the trajectory type that will be generate by the planner which has to match.
 *
 * Note that planning in task space is always decentralized and there are no centralized planner/trajectories in task
 * space. Therefore, the above argumentation is limited to configuration space and the implementation in task space is
 * less involved but similar.
 *
 */
class Trajectory {
public:
    //! Virtual destructor.
    virtual ~Trajectory() = default;

    //! Check the trajectory validity using the environment model of a defined context.
    /*!
     * @param context Context whose EnvironmentModelContainer is used for collision checks.
     * @return Flag indicating whether the trajectory is valid.
     */
    virtual bool isValid(const Context& context) const = 0;
};
} // namespace M2A::DualArm
