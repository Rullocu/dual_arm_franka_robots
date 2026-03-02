/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/utils/ContextConsumer.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <memory>
#include <vector>

namespace M2A::DualArm {
//! Path planner acting in task space that checks direct connection between the provided waypoints.
/*!
 * Implements the planning function for the coordTaskTS task and will fail for other tasks.
 */
class PtpPlannerTS final : public ContextConsumer {
public:
    //! Specialized constructor.
    /*!
     * @param context Context used for planning.
     * @param robot Robot for which the path planner should plan paths.
     */
    explicit PtpPlannerTS(const Context& context, const Robot& robot);

    //! Virtual destructor.
    ~PtpPlannerTS() final = default;

    //! Planning function for a coordTaskTS.
    /*!
     * It will plan the paths for all robots separately (decoupled approach) and ignores collisions between both robots.
     *
     * @param waypoints Goal waypoints in task space as homogenous transformation matrices.
     * @return Path in task space.
     */
    std::pair<std::vector<Eigen::Vector3d>, std::vector<Eigen::Quaterniond>> plan(
        const std::vector<Eigen::Isometry3d>& waypoints) const;

    //! Get name of the path planner.
    std::string getName() const { return "PptPlannerTS"; }

private:
    //! Robot for which the path planner plans for.
    const Robot m_robot;
};
} // namespace M2A::DualArm
