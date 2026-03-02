/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "broccoli/io/logging/ColumnBasedLogFileData.hpp"
#include <Eigen/Dense>
#include <broccoli/core/Time.hpp>
#include <broccoli/io/logging/TemporalLogFileData.hpp>
#include <pthread.h>
#include <string>

namespace M2A::DualArm {
//! Prototype of a planning context container class, e.g. RobotDataContainer.
/*!
 * The class inherits from TemporalLogFileData which is a generic log data container implemented as an ABC that is
 * encoding its own data members for writing to a log file. The data itself is encoded as a character stream
 * which is represented by std::vector of dynamic size using std::vector::reserve() in cases where the size of
 * new data is known. Encoding its own data is performed via encodeDataToLogStream().
 * The final log file will be a column-based temporal log-file, i.e. there is a column for the current time step
 * and one column for each parameter (e.g. joint velocity).
 * The ContextContainer class adds specifically a version control system for the corresponding TemporalLogFileData
 * and formatting options such as adding column header names etc. The latter are part of the
 * TemporalLogFileData class. The members are protected by a mutex (\ref m_mutex). It is taken from pthread
 * because there is the open to specifically lock for a read access. That way many threads can read at the same
 * time (of course this is not true for the write access).
 * External access to the data (by setters/getters) is thread-safe.
 *
 * \par Version Control System
 * Every change of protected data (except for \ref setContainerTime()) triggers an incrementation of the
 * version counter as implemented in the setProtectedData() function below. This can be used for detecting changes
 * in the data. If updated with unchanged data the version counter will not trigger.
 */
class ContextContainer : public broccoli::io::TemporalLogFileData {
public:
    //! Constructor
    /*!
      \param [in] name Initializes the identifying name of the container.
     */
    explicit ContextContainer(std::string name);

    //! Copy constructor (**not** thread-safe, should only be called by thread-safe wrapper (to be implemented by
    //! derived class))
    /*!
     * Necessary to ensure that the copied element has a different mutex than the original one.
     * \param [in] original Reference to original object.
     */
    ContextContainer(const ContextContainer& original);

    //! Copy assignment operator (**not** thread-safe, should be protected by derived class)
    /*!
     * Necessary to ensure that the copied element has a different mutex than the original one.
     * \param [in] reference Reference to reference object.
     * \return Pointer to this instance.
     */
    ContextContainer& operator=(const ContextContainer& reference);

protected:
    //! Encode snapshot of current data in container to log stream.
    /*!
     * This function encodes the data specified within this function to the output stream which is put into the
     * log file. It calls e.g. the addLogData(stream, m_array) to add an array to the stream.
     * The function helps to automatically add the time information to the log file. The time is updated
     * with the logFileData.setLogTime(currentTime) before adding something to the buffer.
     */
    void encodeTimeDataToLogStream(broccoli::io::ColumnBasedLogStream& /*stream*/) const override{};

    //! Read-write mutex for thread-safety.
    mutable pthread_rwlock_t m_mutex;
    //! Name of the container.
    std::string m_name;
    //! Version counter getting updated with each change.
    uint64_t m_version;
    //! Time of last update of the container.
    broccoli::core::Time m_lastVersionChange;
    //! Current time of the container used for remembering the time of last change of the container.
    broccoli::core::Time m_containerTime;

    //! Setter template for protected data (**thread-safe**)
    /*!
     * Automatically detects changes and updates the version counter if a
     * change has been detected.
     *
     * \param [in] newValue New value for specified member.
     * \param [in] data Pointer to member to change.
     */
    template <typename T> inline void setProtectedData(const T& newValue, T* data)
    {
        pthread_rwlock_wrlock(&m_mutex); // Lock protected memory for write
        if (!(newValue == *data)) { // Check, if new value differs from old value
            *data = newValue; // Set value
            m_version++; // Update version
            m_lastVersionChange = m_containerTime; // Remember this event
        }
        pthread_rwlock_unlock(&m_mutex); // Unlock protected memory
    }

    //! Getter template for protected data (**thread-safe**)
    /*!
     * \param [in] data Pointer to member from which we want to get the value.
     * \return Requested data of specified member.
     */
    template <typename T> inline T getProtectedData(const T* const data) const
    {
        pthread_rwlock_rdlock(&m_mutex); // Lock protected memory for read
        T returnValue = *(data); // Store data to temporary variable
        pthread_rwlock_unlock(&m_mutex); // Unlock protected memory
        return returnValue; // Return temporary variable
    }

public:
    //! Getter for \ref m_name.
    std::string getName() const { return getProtectedData<std::string>(&m_name); }

    //! Getter for \ref m_version.
    uint64_t getVersion() const { return getProtectedData<uint64_t>(&m_version); }

    //! Getter for \ref m_lastVersionChange.
    broccoli::core::Time getLastVersionChange() const
    {
        return getProtectedData<broccoli::core::Time>(&m_lastVersionChange);
    }

    //! Getter for \ref m_containerTime.
    broccoli::core::Time getContainerTime() const { return getProtectedData<broccoli::core::Time>(&m_containerTime); }

    //! **Thread-safe setter for:** \copybrief containerTime()
    /*! \warning Does not increment the version counter! */
    void setContainerTime(const broccoli::core::Time& newValue)
    {
        pthread_rwlock_wrlock(&m_mutex); // Lock protected memory for write
        m_containerTime = newValue; // Set value
        pthread_rwlock_unlock(&m_mutex); // Unlock protected memory
    }
};
} // namespace M2A::DualArm
