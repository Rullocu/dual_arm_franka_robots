/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/context/container/LoggingDataContainer.hpp"

//! Specialized constructor that is required for logging with broccoli::io::LogFile.
M2A::DualArm::LoggingDataContainer::LoggingDataContainer()
    : ContextContainer("Logging")
{
}

//! Encode snapshot of current member data to log stream.
void M2A::DualArm::LoggingDataContainer::encodeTimeDataToLogStream(broccoli::io::ColumnBasedLogStream& stream) const
{
    pthread_rwlock_rdlock(&m_mutex);
    stream.addData(m_logData.m_q, "q");
    stream.addData(m_logData.m_qDot, "qDot");
    stream.addData(m_logData.m_qDes, "qDes");
    stream.addData(m_logData.m_qDotDes, "qDotDes");
    stream.addData(m_logData.m_qDDotDes, "qDDotDes");
    stream.addData(m_logData.m_wTrans, "wTrans");
    stream.addData(m_logData.m_wRot, "wRot");
    stream.addData(m_logData.m_wDotTrans, "wDotTrans");
    stream.addData(m_logData.m_wDotRot, "wDotRot");
    pthread_rwlock_unlock(&m_mutex);
}

//! Logs the user-defined data in LogData.
void M2A::DualArm::LoggingDataContainer::setLogData(LogData&& data)
{
    pthread_rwlock_wrlock(&m_mutex);
    m_version++;
    m_lastVersionChange = m_containerTime;
    m_logData = data;
    pthread_rwlock_unlock(&m_mutex);
}
