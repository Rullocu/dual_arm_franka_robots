/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/path/Path.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include <Eigen/Core>

namespace M2A::DualArm {
//! Stores the waypoints for a decentralized task space path.
class PathDTS : public Path {
public:
    //! Virtual destructor.
    ~PathDTS() final = default;

    //! Translational waypoints in task space for all robots in [m].
    std::array<std::vector<Eigen::Vector3d>, NUM_OF_ROBOTS> m_translations;

    //! Rotational waypoints in task space for all robots as quaternions.
    std::array<std::vector<Eigen::Quaterniond>, NUM_OF_ROBOTS> m_rotations;
};
} // namespace M2A::DualArm
