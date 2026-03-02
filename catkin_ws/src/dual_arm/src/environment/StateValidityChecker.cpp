/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/environment/StateValidityChecker.hpp"
#include "dual_arm/utils/utility_functions.hpp"

//! Specialized constructor.
M2A::DualArm::StateValidityChecker::StateValidityChecker(const Robot& robot,
    const ompl::base::SpaceInformationPtr& spaceInformationPtr,
    const EnvironmentModelContainer& environmentModelContainer)
    : ompl::base::StateValidityChecker{ spaceInformationPtr }
    , m_robot{ robot }
    , m_environmentModelContainer{ environmentModelContainer }
{
}

//! Standard state validity checking function for the OMPL-API.
bool M2A::DualArm::StateValidityChecker::isValid(const ompl::base::State* state) const
{
    if (m_robot != Robot::dual) {
        return m_environmentModelContainer.isValid(m_robot, omplState2Eigen<7>(state));
    }
    Eigen::Matrix<double, 7, 1> q1 = Eigen::Matrix<double, 7, 1>::Zero();
    for (int ii = 0; ii < 7; ++ii) {
        q1[ii] = state->as<ompl::base::RealVectorStateSpace::StateType>()->values[ii];
    }
    Eigen::Matrix<double, 7, 1> q2 = Eigen::Matrix<double, 7, 1>::Zero();
    for (int ii = 7; ii < 14; ++ii) {
        q2[ii - 7] = state->as<ompl::base::RealVectorStateSpace::StateType>()->values[ii];
    }
    return m_environmentModelContainer.isValid({ q1, q2 });
}
