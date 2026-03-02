/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "broccoli/geometry/ssv/SSVLineElement.hpp"
#include <Eigen/Geometry>
#include <geometric_shapes/shapes.h>

namespace M2A::DualArm {
//! Representation of an SSV line element.
/*!
 * The SSV library defines a SSV line element with two points and a radius. However, e.g. for the robot we read the
 * modeling parameters from the panda_arm.xacro. Within that file, the collision modeling of the robot links is done
 * with cylinders associated with a length, a radius, a translation and a rotation. Therefore, we also define the
 * SSV elements that model the robot accordingly. Thus, we have different parameters to define a SSV line element
 * than the SSV library uses. This struct serves as an interface between our modeling approach and the approach of
 * the SSV library.
 * Note that currently the robot is modeled with line elements only.
 */
struct SSVLine {
    //! Radius of the line element in [m].
    const double m_radius;
    //! Length of the line element in [m].
    const double m_length;
    //! Translation of the origin of the line element w.r.t. the origin of the segment that it is attached to.
    /*!
     * Each SSV element is attached to a segment, e.g. a robot link. The line element has a reference frame and the
     * segment has a reference frame.
     * We define the reference frame of the line element according to: http://wiki.ros.org/urdf/XML/link.
     * Therein, in the <cylinder> collision tag they describe the origin of the cylinder: the origin of the cylinder
     * is in its center and the z-axis is along the axis of the cylinder. Similarly, we define the origin of the
     * line element.
     * We define the reference frame of the segment as within the panda_arm.xacro. Thus, we also use the values
     * given in panda_arm.xacro to align the SSV element w.r.t. the SSV segments.
     * The \ref m_xyz is the translation of the SSV line element w.r.t. the SSV segment.
     */
    const Eigen::Vector3d m_xyz;
    //! Rotation of the frame of the line element w.r.t. the frame of the segment that it is attached to.
    /*!
     * See M2A::DualArm::SSVSceneContainer::SSVLine::m_xyz.
     * The \ref m_rpy is the rotation of the SSV line element w.r.t. the SSV segment as roll, pitch and yaw.
     */
    const Eigen::Vector3d m_rpy;

    //! Generate a SSV line element based on the underlying data.
    /*!
     * @return SSV line element with correct pose inside the segment it is attached to.
     */
    broccoli::geometry::SSVLineElement generateSSV() const;
};
} // namespace M2A::DualArm
