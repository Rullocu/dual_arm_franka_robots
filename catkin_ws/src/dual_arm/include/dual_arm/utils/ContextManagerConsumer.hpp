/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/ContextManager.hpp"
#include <cassert>

namespace M2A::DualArm {
//! Owns a const pointer to a ContextManager object.
/*!
 * Some submodules like the MotionController need access to the ContextManager in order to e.g. update the robot state
 * within each control cycle.
 */
class ContextManagerConsumer {
public:
    //! Virtual destructor.
    virtual ~ContextManagerConsumer() = default;

    //! Set the used ContextManager object.
    virtual void setContextManager(ContextManager& contextManager) { m_contextManager = &contextManager; }

    //! Returns a pointer to the const ContextManager object.
    const ContextManager* const getContextManager() const
    {
        assert(m_contextManager != nullptr
            && "ContextManagerConsumer.hpp: Must use setContextManager() on ContextManagerConsumer objects!");
        return m_contextManager;
    }

    //! Returns a pointer to the const ContextManager object.
    ContextManager* const getContextManagerNonConst() const
    {
        assert(m_contextManager != nullptr
            && "ContextManagerConsumer.hpp: Must use setContextManager() on ContextManagerConsumer objects!");
        return m_contextManager;
    }

private:
    //! Pointer to a ContextManager object.
    ContextManager* m_contextManager = nullptr;
};
} // namespace M2A::DualArm
