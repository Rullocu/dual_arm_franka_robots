/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/container/EnvironmentModelContainer.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <ompl/base/SpaceInformation.h>
#include <ompl/base/State.h>
#include <ompl/base/StateValidityChecker.h>

namespace M2A::DualArm {
//! State validity checker that has to be used along with the OMPL-based planners.
/*!
 * Using OMPL-based motion planners (like PRM etc.) also requires to use OMPL-based state validity checkers, i.e.
 * these state validity checkers need to be derived from ompl::base::StateValidityChecker. This interface
 * class has implemented the necessary public interface required by OMPL, e.g. the
 * isValid(const ompl::base::State* state) function.
 */
class StateValidityChecker : public ompl::base::StateValidityChecker {
public:
    //! Specialized constructor.
    /*!
     * @param robot Robot for which the states will be checked.
     * @param spaceInformationPtr See <a href="https://ompl.kavrakilab.org/stateValidation.html">here</a>.
     * @param environmentModelContainer Reference to an EnvironmentModelContainer used for collision checks.
     */
    explicit StateValidityChecker(const Robot& robot, const ompl::base::SpaceInformationPtr& spaceInformationPtr,
        const EnvironmentModelContainer& environmentModelContainer);

    //! Virtual destructor.
    ~StateValidityChecker() override = default;

    //! Standard state validity checking function for the OMPL-API.
    /*!
     * The OMPL-based global planners need a specific function definition for their state validity checkers.
     * To be able to check validity of states within a global planner that is derived from OMPL, a ompl::base::State*
     * has to be passed.
     *
     * @param [in] state OMPL representation of the current robot state.
     * @return true if the state is valid, false otherwise.
     */
    bool isValid(const ompl::base::State* state) const override;

private:
    //! Robot for which the validity has to be checked.
    const Robot m_robot;

    //! EnvironmentModelContainer of the corresponding MotionPlanner used for collision/distance computations.
    const EnvironmentModelContainer& m_environmentModelContainer;
};
} // namespace M2A::DualArm
