/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/trajectory/Trajectory.hpp"
#include "dual_arm/utils/ContextManagerConsumer.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <franka/control_types.h>
#include <franka/duration.h>
#include <franka/robot_state.h>
#include <memory>
#include <variant>

namespace M2A::DualArm {
//! Motion controller class.
/*!
 * The MotionController is used to control the robot in a 1 kHz cycle. It takes a planned trajectory as input by the
 * corresponding setTrajectory(...) member function. It is a ContextManagerConsumer to set the robot states, i.e. sensor
 * data during evaluation of the trajectories. The overloaded () operator allows to evaluated the trajectory within
 * each control cycle.
 */
class MotionController : public ContextManagerConsumer {
public:
    //! Virtual destructor.
    virtual ~MotionController() = default;

    //! Setter for the trajectory that needs to be controlled by the motion controller instance.
    /*!
     * The passed trajectory will be transformed in the correct trajectory type that can be controlled with the
     * underlying motion controller. A dynamic_cast ensures a proper down cast of the base class pointer. A success
     * check is performed during the dynamic_cast to ensure that the right trajectory type is passed to the controller.
     * Of course, a specific controller can not control any type of trajectory but just the ones that it was designed
     * for. E.g. the SimpleControllerJS can only control a SplineDJS/SplineCJS trajectory.
     *
     * @param trajectory Trajectory to be controlled by this controller type.
     * @return Success indicator.
     */
    virtual bool setTrajectory(std::unique_ptr<Trajectory>&& trajectory) = 0;

    //! Overloaded () operator to evaluate the underlying trajectory on the real robot.
    /*!
     * Depending on the controller the return type are either the desired joint torques or joint velocities.
     *
     * Note that there are different trajectories: e.g. decoupled trajectories (one trajectory for each robot) or
     * coupled trajectories (one common trajectory with 14 DoF for both robots). In any case, the () operator needs to
     * be overloaded such that one 7 DoF control command per robot can be retrieved by providing the corresponding ID of
     * the robot.
     *
     * @param robot ID of the robot that needs to be controlled.
     * @param robotState Current robot state, i.e. sensor data.
     * @param period Duration of last control cycle [s].
     * @return Reference joint velocity or torque values.
     */
    virtual std::variant<franka::JointVelocities, franka::Torques> operator()(
        const Robot& robot, const franka::RobotState& robotState, franka::Duration period)
        = 0;

    //! Overloaded () operator to evaluate the underlying trajectory during simulation.
    /*!
     * Depending on the controller the return type are either the desired joint torques or joint velocities.
     *
     * Note that there are different trajectories: e.g. decoupled trajectories (one trajectory for each robot) or
     * coupled trajectories (one common trajectory with 14 DoF for both robots). In any case, the () operator needs to
     * be overloaded such that one 7 DoF control command per robot can be retrieved by providing the corresponding ID of
     * the robot.
     *
     * @param robot ID of the robot that needs to be controlled.
     * @param robotState Current robot state, i.e. simulated sensor data.
     * @param period Duration of last control cycle [s].
     * @return Reference joint velocity or torque values and a flag indicating whether the trajectory is finished.
     */
    virtual std::tuple<Eigen::Matrix<double, 7, 1>, bool> operator()(
        const Robot& robot, const moveit::core::RobotState& robotState, double period)
        = 0;
};
} // namespace M2A::DualArm
