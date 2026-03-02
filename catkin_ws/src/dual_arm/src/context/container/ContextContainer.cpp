/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/context/container/ContextContainer.hpp"
#include <utility>

//! Constructor.
M2A::DualArm::ContextContainer::ContextContainer(std::string name)
    : m_mutex(PTHREAD_RWLOCK_INITIALIZER)
    , m_name(std::move(name))
    , m_version(0)
    , m_lastVersionChange(0)
    , m_containerTime(0)
{
}

//! Copy Constructor.
M2A::DualArm::ContextContainer::ContextContainer(const ContextContainer& original)
    : TemporalLogFileData(original)
    , m_mutex(PTHREAD_RWLOCK_INITIALIZER) // m_mutex = DO NOT COPY FROM ORIGINAL (use own mutex)
    , m_name(original.m_name)
    , m_version(original.m_version)
    , m_lastVersionChange(original.m_lastVersionChange)
    , m_containerTime(original.m_containerTime)
{
}

//! Copy assignment operator.
M2A::DualArm::ContextContainer& M2A::DualArm::ContextContainer::operator=(const ContextContainer& reference)
{
    // Avoid self-assignment.
    if (this == &reference) {
        return *this;
    }
    // Copy data.
    broccoli::io::TemporalLogFileData::operator=(reference);
    // m_mutex = DO NOT COPY FROM ORIGINAL (use own mutex)
    m_name = reference.m_name;
    m_version = reference.m_version;
    m_lastVersionChange = reference.m_lastVersionChange;
    m_containerTime = reference.m_containerTime;
    return *this;
}
