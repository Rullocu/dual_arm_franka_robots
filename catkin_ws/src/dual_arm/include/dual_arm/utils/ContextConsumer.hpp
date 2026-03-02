/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/Context.hpp"
#include <cassert>

namespace M2A::DualArm {
//! Owns a const pointer to a Context object.
/*!
 * Some submodules like the PathPlanner and the TrajectoryPlanner need access to a Context in order to e.g.
 * check robot states.
 */
class ContextConsumer {
public:
    //! Virtual destructor.
    virtual ~ContextConsumer() = default;

    //! Set the used Context object.
    virtual void setContext(const Context& context) { m_context = &context; }

    //! Returns a pointer to the const Context object.
    const Context* const getContext() const
    {
        assert(m_context != nullptr && "ContextConsumer.hpp: Must use setContext() on ContextConsumer objects!");
        return m_context;
    }

private:
    //! Pointer to a Context object.
    Context const* m_context = nullptr;
};
} // namespace M2A::DualArm
