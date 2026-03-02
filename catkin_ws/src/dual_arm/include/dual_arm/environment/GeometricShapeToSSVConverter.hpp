/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "broccoli/geometry/ssv/SSVLineElement.hpp"
#include "broccoli/geometry/ssv/SSVPointElement.hpp"
#include "broccoli/geometry/ssv/SSVTriangleElement.hpp"
#include <Eigen/Geometry>
#include <geometric_shapes/shapes.h>

namespace M2A::DualArm {
//! Converter for MoveIt!-based geometric shapes to SSV elements.
struct GeometricShapeToSSVConverter {
    //! Convert a MoveIt! sphere to a SSV point element.
    /*!
     * The MoveIt! Cylinder is in its origin and therefore a transform is added.
     *
     * We define the reference frame of the point to be in its center.
     *
     * @param cylinder MoveIt! sphere.
     * @param transform Transform of the element w.r.t. the world frame.
     * @return SSV point element.
     */
    static broccoli::geometry::SSVPointElement convert(
        const shapes::Sphere& sphere, const Eigen::Isometry3d& transform);

    //! Convert a MoveIt! cylinder to a SSV line element.
    /*!
     * The MoveIt! Cylinder is in its origin and therefore a transform is added.
     *
     * We define the reference frame of the line element according to: http://wiki.ros.org/urdf/XML/link.
     * Therein, in the <cylinder> collision tag they describe the origin of the cylinder: the origin of the cylinder
     * is in its center and the z-axis is along the axis of the cylinder. Similarly, we define the origin of the
     * line element.
     *
     * @param cylinder MoveIt! Cylinder.
     * @param transform Transform of the element w.r.t. the world frame.
     * @return SSV line element.
     */
    static broccoli::geometry::SSVLineElement convert(
        const shapes::Cylinder& cylinder, const Eigen::Isometry3d& transform);

    //! Convert a MoveIt! box to SSV triangle elements.
    /*!
     * The MoveIt! box is in its origin and therefore a transform is added.
     *
     * The box is represented by 12 triangle elements (two per side).
     * We define the reference frame of the triangle element \ToDo (Kowalski): How is the origin defined?.
     *
     * @param cylinder MoveIt! Cylinder.
     * @param transform Transform of the element w.r.t. the world frame.
     * @return SSV line element.
     */
    static std::vector<broccoli::geometry::SSVTriangleElement> convert(
        const shapes::Box& box, const Eigen::Isometry3d& transform);
};
} // namespace M2A::DualArm
