/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/Context.hpp"
#include "dual_arm/trajectory/Trajectory.hpp"
#include <Eigen/Core>
#include <optional>
#include <tuple>

namespace M2A::DualArm {
//! Pure abstract base class that defines the interface for a continuous trajectory in joint space.
/*!
 * The trajectory allows to commute the reference joint signals based on an evaluation of the current time.
 * Virtual inheritance (see detailed description of M2A::DualArm::Trajectory).
 */
class TrajectoryContJS : virtual public Trajectory {
public:
    //! Virtual destructor.
    ~TrajectoryContJS() override = default;

    //! Evaluation of the trajectory that returns the reference joint signals.
    /*!
     * The trajectory is evaluated both in planning phases as well as for the control of the robot.
     *
     * @param robot ID of the robot to control.
     * @param time Current time at which the trajectory has to be evaluated.
     * @return Reference joint position, velocity and acceleration. Optional, as the trajectory for one robot might not
     * exist (SingleMove).
     */
    virtual std::optional<
        std::tuple<Eigen::Matrix<double, 7, 1>, Eigen::Matrix<double, 7, 1>, Eigen::Matrix<double, 7, 1>>>
    evaluate(const Robot& robot, double time) const = 0;

    //! Checks whether the trajectory is finished with execution.
    /*!
     * @param robot Robot whose trajectory has to be checked whether it is finished.
     * @param time Current execution time of the trajectory.
     * @return Is the trajectory execution finished?
     */
    virtual bool isFinished(const Robot& robot, double time) const = 0;

    //! Get the duration of the underlying trajectories.
    /*!
     * @param robot ID of the robot for which the trajectory duration needs returned.
     */
    virtual double getDuration(const Robot& robot) const = 0;
};
} // namespace M2A::DualArm
