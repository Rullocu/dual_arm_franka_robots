/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/path/Path.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include <Eigen/Core>

namespace M2A::DualArm {
//! Stores the waypoints for a decentralized joint space path.
class PathDJS : public Path {
public:
    //! Virtual destructor.
    ~PathDJS() final = default;

    //! Waypoints in joint space for all robots as joint angles in [rad].
    std::array<std::vector<Eigen::Matrix<double, 7, 1>>, NUM_OF_ROBOTS> m_paths;
};
} // namespace M2A::DualArm
