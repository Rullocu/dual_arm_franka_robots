/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/container/ContextContainer.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include <Eigen/Core>

namespace M2A::DualArm {
//! Context container for logging data in experiments.
class LoggingDataContainer final : public ContextContainer {
public:
    //! Specialized constructor that is required for logging with broccoli::io::LogFile.
    LoggingDataContainer();

    //! Default destructor.
    ~LoggingDataContainer() override = default;

    //! User-defined struct with the required logging data.
    struct LogData {
        //! Current measured joint angles of both robots in [rad].
        std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS> m_q;
        //! Current measured joint velocities of both robots in [rad/s].
        std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS> m_qDot;
        //! Current desired joint angles of both robots in [rad].
        std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS> m_qDes;
        //! Current desired joint velocities of both robots in [rad/s].
        std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS> m_qDotDes;
        //! Current desired joint accelerations of both robots in [rad/s^2].
        std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS> m_qDDotDes;
        //! Current flange position for both robots w.r.t. their base in [m].
        std::array<Eigen::Vector3d, NUM_OF_ROBOTS> m_wTrans;
        //! Current flange orientation for both robots w.r.t. their base as Quaternion
        std::array<Eigen::Quaterniond, NUM_OF_ROBOTS> m_wRot;
        //! Current translational flange velocity for both robots w.r.t. their base in [m/s].
        std::array<Eigen::Vector3d, NUM_OF_ROBOTS> m_wDotTrans;
        //! Current rotational flange velocity for both robots w.r.t. their base in [rad/s].
        std::array<Eigen::Vector3d, NUM_OF_ROBOTS> m_wDotRot;
    };

protected:
    //! Encode snapshot of current member data to log stream.
    /*!
     * @copydetails ContextContainer::encodeTimeDataToLogStream(broccoli::io::ColumnBasedLogStream& stream).
     */
    void encodeTimeDataToLogStream(broccoli::io::ColumnBasedLogStream& stream) const final;

private:
    //! Container for logging data.
    LogData m_logData;

public:
    //! Logs the user-defined data in LogData.
    /*!
     * @param data Data to be logged.
     */
    void setLogData(LogData&& data);
};
} // namespace M2A::DualArm
