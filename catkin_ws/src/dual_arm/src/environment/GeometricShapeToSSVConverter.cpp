/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/environment/GeometricShapeToSSVConverter.hpp"

//! Convert a MoveIt! sphere to a SSV point element.
broccoli::geometry::SSVPointElement M2A::DualArm::GeometricShapeToSSVConverter::convert(
    const shapes::Sphere& sphere, const Eigen::Isometry3d& transform)
{
    broccoli::geometry::SSVPointElement pointElement(Eigen::Vector3d(0, 0, 0), sphere.radius);
    pointElement.translate(transform.translation());
    pointElement.rotate(transform.linear());
    return pointElement;
}

//! Convert a MoveIt! cylinder to a SSV line element.
broccoli::geometry::SSVLineElement M2A::DualArm::GeometricShapeToSSVConverter::convert(
    const shapes::Cylinder& cylinder, const Eigen::Isometry3d& transform)
{
    broccoli::geometry::SSVLineElement lineElement(
        Eigen::Vector3d(0, 0, -cylinder.length / 2), Eigen::Vector3d(0, 0, cylinder.length / 2), cylinder.radius);
    lineElement.translate(transform.translation());
    lineElement.rotate(transform.linear());
    return lineElement;
}

//! Convert a MoveIt! box to SSV triangle elements.
std::vector<broccoli::geometry::SSVTriangleElement> M2A::DualArm::GeometricShapeToSSVConverter::convert(
    const shapes::Box& box, const Eigen::Isometry3d& transform)
{
    const double radius = 0.001;
    std::vector<broccoli::geometry::SSVTriangleElement> triangleElements
        = { { { { -box.size[0] / 2, -box.size[1] / 2, -box.size[2] / 2 },
                  { +box.size[0] / 2, -box.size[1] / 2, -box.size[2] / 2 },
                  { -box.size[0] / 2, +box.size[1] / 2, -box.size[2] / 2 }, radius },
            { { +box.size[0] / 2, +box.size[1] / 2, -box.size[2] / 2 },
                { +box.size[0] / 2, -box.size[1] / 2, -box.size[2] / 2 },
                { -box.size[0] / 2, +box.size[1] / 2, -box.size[2] / 2 }, radius },
            { { -box.size[0] / 2, -box.size[1] / 2, box.size[2] / 2 },
                { +box.size[0] / 2, -box.size[1] / 2, box.size[2] / 2 },
                { -box.size[0] / 2, +box.size[1] / 2, box.size[2] / 2 }, radius },
            { { +box.size[0] / 2, +box.size[1] / 2, box.size[2] / 2 },
                { +box.size[0] / 2, -box.size[1] / 2, box.size[2] / 2 },
                { -box.size[0] / 2, +box.size[1] / 2, box.size[2] / 2 }, radius },

            { { -box.size[0] / 2, -box.size[1] / 2, -box.size[2] / 2 },
                { -box.size[0] / 2, -box.size[1] / 2, +box.size[2] / 2 },
                { -box.size[0] / 2, +box.size[1] / 2, -box.size[2] / 2 }, radius },
            { { -box.size[0] / 2, +box.size[1] / 2, +box.size[2] / 2 },
                { -box.size[0] / 2, -box.size[1] / 2, +box.size[2] / 2 },
                { -box.size[0] / 2, +box.size[1] / 2, -box.size[2] / 2 }, radius },
            { { box.size[0] / 2, -box.size[1] / 2, -box.size[2] / 2 },
                { box.size[0] / 2, -box.size[1] / 2, +box.size[2] / 2 },
                { box.size[0] / 2, +box.size[1] / 2, -box.size[2] / 2 }, radius },
            { { box.size[0] / 2, +box.size[1] / 2, +box.size[2] / 2 },
                { box.size[0] / 2, -box.size[1] / 2, +box.size[2] / 2 },
                { box.size[0] / 2, +box.size[1] / 2, -box.size[2] / 2 }, radius },

            { { -box.size[0] / 2, -box.size[1] / 2, -box.size[2] / 2 },
                { -box.size[0] / 2, -box.size[1] / 2, +box.size[2] / 2 },
                { +box.size[0] / 2, -box.size[1] / 2, -box.size[2] / 2 }, radius },
            { { +box.size[0] / 2, -box.size[1] / 2, +box.size[2] / 2 },
                { -box.size[0] / 2, -box.size[1] / 2, +box.size[2] / 2 },
                { +box.size[0] / 2, -box.size[1] / 2, -box.size[2] / 2 }, radius },
            { { -box.size[0] / 2, box.size[1] / 2, -box.size[2] / 2 },
                { -box.size[0] / 2, box.size[1] / 2, +box.size[2] / 2 },
                { +box.size[0] / 2, box.size[1] / 2, -box.size[2] / 2 }, radius },
            { { +box.size[0] / 2, box.size[1] / 2, +box.size[2] / 2 },
                { -box.size[0] / 2, box.size[1] / 2, +box.size[2] / 2 },
                { +box.size[0] / 2, box.size[1] / 2, -box.size[2] / 2 }, radius } } };

    for (auto& element : triangleElements) {
        element.translate(transform.translation());
        element.rotate(transform.linear());
    }
    return triangleElements;
}
