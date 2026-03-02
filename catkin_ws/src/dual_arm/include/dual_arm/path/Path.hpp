/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include <vector>

namespace M2A::DualArm {
//! A path is defined as a sequence of waypoints.
class Path {
public:
    //! Virtual destructor.
    virtual ~Path() = default;
};
} // namespace M2A::DualArm
