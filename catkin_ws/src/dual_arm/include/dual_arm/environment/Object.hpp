/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include <Eigen/Geometry>
#include <geometric_shapes/shapes.h>
#include <memory>

namespace M2A::DualArm {
//! This structure is defining all the necessary information for an environment object.
/*!
 * An environment object may consist of several shapes::Shape.
 */
struct Object {
    //! Identifier, e.g. "table". Is also used within the MoveIt! data structure of the PlanningScene.
    std::string m_name{ "none" };
    //! List of the corresponding simplified geometries (shapes::Shape is an abstract base class).
    std::vector<std::shared_ptr<shapes::Shape>> m_shapes{};
    //! Pose of the shapes within \ref m_shapes.
    std::vector<Eigen::Isometry3d> m_poses{ 0 };
};
} // namespace M2A::DualArm
