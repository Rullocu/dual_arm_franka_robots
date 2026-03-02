/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/path/Path.hpp"
#include "dual_arm/utils/ContextConsumer.hpp"
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <ros/console.h>
#include <string>

namespace M2A::DualArm {
//! Base class to calculate waypoints, i.e. a feasible path, based on a provided task.
/*!
 * Has implemented the virtual planning function that needs to be part of every path planner that should be
 * implemented. Inherits from the ContextConsumer to have a knowledgebase with which it can plan.
 *
 * Defines the following three interfaces as member functions. Note that note every planner must implement a planning
 * logic for each interface. It is possible to not implement a interface. In this case, the specific path planner (and
 * thus motion planner) will fail and another motion planner (running in parallel) has to handle the query.
 *
 * 1. coordTaskJS: plan(const std::array<std::vector<Eigen::Matrix<double, 7, 1>>, NUM_OF_ROBOTS>& coordTaskJS)
 *    ---
 *    This first interface implements path planning for a coordinated task in joint space. The corresponding waypoints
 *    for each robot are provided within a std::vector. Note that in the "normal" case only one element is in the
 *    std::vector (the goal configuration). However, in certain occasions it might be desired to pass through specified
 *    waypoints.
 *
 * 2. coordTaskTS: plan(const std::array<std::vector<Eigen::Isometry3d>, NUM_OF_ROBOTS>& coordTaskTS)
 *    ---
 *    This first interface implements path planning for a coordinated task in task space. The corresponding waypoints
 *    for each robot are provided within a std::vector. Note that in the "normal" case only one element is in the
 *    std::vector (the goal configuration). However, in certain occasions it might be desired to pass through specified
 *    waypoints.
 *
 * 3. coopTask: plan(const std::pair<std::vector<Eigen::Isometry3d>, unsigned int>& coopTask)
 *    ---
 *    This first interface implements path planning for a cooperative task. Thereby, for a specific apriori known object
 *    (e.g. blue box with 200 x 150 x 100 mm), waypoints are given that the object should move through.
 */
class PathPlanner : public ContextConsumer {
public:
    //! Virtual destructor.
    ~PathPlanner() override = default;

    //! Planning function for a coordinated task in joint space.
    /*!
     * @param waypoints Goal waypoints in joint space [rad].
     * @return Path object.
     */
    virtual std::unique_ptr<Path> plan(
        const std::array<std::vector<Eigen::Matrix<double, 7, 1>>, NUM_OF_ROBOTS>& coordTaskJS) const
    {
        ROS_WARN_STREAM(getName() << ": Can not plan for a coordinated task in joint space!");
        return std::unique_ptr<Path>{ nullptr };
    }

    //! Planning function for a coordinated task in task space.
    /*!
     * @param waypoints Goal waypoints in task space as homogenous transformation matrices.
     * @return Path object.
     */
    virtual std::unique_ptr<Path> plan(
        const std::array<std::vector<Eigen::Isometry3d>, NUM_OF_ROBOTS>& coordTaskTS) const
    {
        ROS_WARN_STREAM(getName() << ": Can not plan for a coordinated task in task space!");
        return std::unique_ptr<Path>{ nullptr };
    }

    //! Planning function for a cooperative task for a specific object..
    /*!
     * @param waypoints Goal waypoints in task space as homogenous transformation matrices.
     * @return Path object.
     */
    virtual std::unique_ptr<Path> plan(const std::pair<std::vector<Eigen::Isometry3d>, unsigned int>& coopTask) const
    {
        ROS_WARN_STREAM(getName() << ": Can not plan for a cooperative task!");
        return std::unique_ptr<Path>{ nullptr };
    }

protected:
    //! Get name of the path planner.
    /*!
     * @return Planner name used for print outs.
     */
    virtual std::string getName() const = 0;
};
} // namespace M2A::DualArm
