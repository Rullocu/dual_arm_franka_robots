/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/controller/MotionController.hpp"
#include "dual_arm/trajectory/Trajectory.hpp"
#include "dual_arm/trajectory/TrajectoryContJS.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <memory>

namespace M2A::DualArm {
//! Simple controller operating that evaluates a TrajectoryContJS.
class SimpleControllerJS final : public MotionController {
public:
    //! Virtual destructor.
    ~SimpleControllerJS() final = default;

    // clang-format off
    //! Overloaded () operator to evaluate the underlying trajectory on the real robot.
    /*!
     * @copydetails MotionController::operator()(const Robot& robot, const franka::RobotState& robotState, franka::Duration period)
     *
     * Simply calls the underlying evaluate() function of the trajectory. The return type are joint velocity values.
     */
    std::variant<franka::JointVelocities, franka::Torques> operator()(
        const Robot& robot, const franka::RobotState& robotState, franka::Duration period) final;
    // clang-format on

    //! Overloaded () operator to evaluate the underlying trajectory during simulation.
    /*!
     * @copydetails MotionController::operator()(const Robot& robot, double period)
     *
     * Simply calls the underlying evaluate() function of the trajectory. The return type are joint velocity values.
     */
    std::tuple<Eigen::Matrix<double, 7, 1>, bool> operator()(
        const Robot& robot, const moveit::core::RobotState& robotState, double period) final;

    //! Setter for \ref m_trajectory.
    /*!
     * @copydetails MotionController::setTrajectory(std::unique_ptr<Trajectory>&& trajectory)
     */
    bool setTrajectory(std::unique_ptr<Trajectory>&& trajectory) final;

private:
    //! Current evaluation time within the continuous \ref m_trajectory.
    std::array<double, NUM_OF_ROBOTS> m_evaluationTimes;

    //! Underlying TrajectoryContJS trajectory that has to be executed.
    std::unique_ptr<TrajectoryContJS> m_trajectory;
};
} // namespace M2A::DualArm
