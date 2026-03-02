/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/path/Path.hpp"
#include "dual_arm/trajectory/Trajectory.hpp"
#include "dual_arm/utils/ContextConsumer.hpp"
#include <memory>

namespace M2A::DualArm {
//! Base class to calculate time parametrization of a path, i.e. a feasible trajectory.
/*!
 * Has implemented the virtual planning function that needs to be part of every trajectory planner that should be
 * implemented. Inherits from the ContextConsumer to have a knowledge base with which it can plan.
 */
class TrajectoryPlanner : public ContextConsumer {
public:
    //! Virtual destructor.
    virtual ~TrajectoryPlanner() = default;

    //! Planning function for a given path.
    /*!
     * The type of the passed path has to fit to the trajectory planner type and will be converted via a dynamic cast.
     * Make sure to have a proper combination of the individual path planners, trajectory planners and motion
     * controllers.
     *
     * @param path Path formulated in either task or joint space.
     * @return Generated trajectory, might be nullptr in case of failure.
     */
    virtual std::unique_ptr<Trajectory> plan(std::unique_ptr<Path>&& path) const = 0;
};
} // namespace M2A::DualArm
