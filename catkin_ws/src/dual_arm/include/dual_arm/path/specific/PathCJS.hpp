/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/path/Path.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include <Eigen/Core>

namespace M2A::DualArm {
//! Stores the waypoints for a centralized joint space path.
class PathCJS : public Path {
public:
    //! Virtual destructor.
    ~PathCJS() final = default;

    //! Waypoints in the coupled joint space composing both robots as joint angles in [rad].
    std::vector<Eigen::Matrix<double, NUM_OF_ROBOTS * 7, 1>> m_path;
};
} // namespace M2A::DualArm
