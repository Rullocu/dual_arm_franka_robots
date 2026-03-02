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
//! Pure abstract base class that defines the interface for a continuous trajectory in task space.
/*!
 * The trajectory allows to commute the reference task space signals based on an evaluation of the current time.
 * Virtual inheritance (see detailed description of M2A::DualArm::Trajectory).
 */
class TrajectoryContTS : virtual public Trajectory {
public:
    //! Virtual destructor.
    ~TrajectoryContTS() override = default;

    //! Evaluation of the trajectory that returns the reference task space signals.
    /*!
     * The trajectory is evaluated both in planning phases as well as for the control of the robot.
     *
     * @param robot ID of the robot to control.
     * @param time Current time at which the trajectory has to be evaluated.
     * @return Reference task space pose, velocity and acceleration. Optional, as the trajectory for one robot might not
     * exist (SingleMove).
     */
    virtual std::optional<std::tuple<Eigen::Isometry3d, Eigen::Matrix<double, 6, 1>, Eigen::Matrix<double, 6, 1>>>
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
