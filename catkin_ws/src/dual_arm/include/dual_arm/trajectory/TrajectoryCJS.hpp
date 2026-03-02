/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/trajectory/Trajectory.hpp"

namespace M2A::DualArm {
//! Defines a centralized joint space trajectory.
/*!
 * @tparam T Type of the trajectory, e.g. broccoli::curve::PolynomialTrajectory<Order, DoF>.
 */
template <typename T> class TrajectoryCJS : virtual public Trajectory {
public:
    //! Virtual destructor.
    ~TrajectoryCJS() override = default;

    //! Check the trajectory validity using the environment model of a defined context.
    /*!
     * @copydetails Trajectory::isValid(const Context& context) const.
     */
    bool isValid(const Context& context) const override = 0;

    //! Container with the centralized trajectory.
    T m_trajectory;
};
} // namespace M2A::DualArm
