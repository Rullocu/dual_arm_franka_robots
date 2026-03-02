/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/environment/SSVLine.hpp"

//! Generate a SSV line element based on the underlying data.
broccoli::geometry::SSVLineElement M2A::DualArm::SSVLine::generateSSV() const
{
    // See detailed description of M2A::DualArm::SSVLine::m_xyz.
    broccoli::geometry::SSVLineElement lineElement(
        Eigen::Vector3d(0, 0, -0.5 * m_length), Eigen::Vector3d(0, 0, 0.5 * m_length), m_radius);
    // Adjust the pose of the line element within the segment.
    Eigen::AngleAxisd roll(m_rpy[0], Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd pitch(m_rpy[1], Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd yaw(m_rpy[2], Eigen::Vector3d::UnitZ());
    Eigen::Quaterniond rotation = yaw * pitch * roll;
    // First rotate, then translation. THIS IS A CONVENTION.
    lineElement.rotate(rotation.matrix());
    lineElement.translate(m_xyz);
    return lineElement;
}
