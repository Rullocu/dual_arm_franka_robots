/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/container/ContextContainer.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <Eigen/Core>
#include <franka_hw/model_base.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>

namespace M2A::DualArm {
//! Context container for the robot data, i.e. the sensor data, kinematics etc.
/*!
 * For the real robot this container gets updated with the setRobotState(...const franka::RobotState&&...). In
 * simulation it gets updates with setRobotState(...const moveit::core::RobotState&...). The container stores the
 * current robot sensor data/simulated sensor data, e.g. joint angles. Thus, the RobotDataContainer ALWAYS represents
 * the REAL ROBOT. In contrast to that, the moveit::core::RobotState that is stored within the RobotModelContainer is
 * used to simulate robot motions/configurations (e.g. during sampling waypoints of the path). Thus, the robot state
 * within the RobotModelContainer does NOT correspond to the real robot, but to a SIMULATED ROBOT.
 */
class RobotDataContainer final : public ContextContainer {
public:
    //! Default constructor.
    /*!
     * Required for logging with broccoli::io::LogFile.
     */
    RobotDataContainer();

    //! Default destructor.
    ~RobotDataContainer() override = default;

private:
    //! Copy constructor (internal) (**not** thread-safe -> should only be called by the thread-safe wrapper).
    /*!
     * \param [in] original Reference to original object.
     */
    RobotDataContainer(const RobotDataContainer& original, const int& /* <- trick used for locking mutex */);

public:
    //! Copy constructor (wrapper) (**thread-safe**).
    /*!
     * Locks the mutex of the original object for reading before calling the internal (protected) constructor. Unlocks
     * original object afterwards.
     *
     * \param [in] original Reference to original object.
     */
    RobotDataContainer(const RobotDataContainer& original);

    //! Copy assignment operator (**thread-safe**).
    /*!
     * Uses own mutex and mutex of the reference object to guarantee thread-safe copying of members. Copy
     * assigning the container happens during context updates of the motion planners.
     *
     * \param [in] reference Reference to reference object.
     * \return Pointer to this instance.
     */
    RobotDataContainer& operator=(const RobotDataContainer& reference);

protected:
    //! Encode snapshot of current member data to log stream.
    /*!
     * @copydetails ContextContainer::encodeTimeDataToLogStream(broccoli::io::ColumnBasedLogStream& stream) const.
     */
    void encodeTimeDataToLogStream(broccoli::io::ColumnBasedLogStream& stream) const final;

private:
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
    //! Current flange Jacobian for both robots w.r.t. their base frame.
    std::array<Eigen::Matrix<double, 6, 7>, NUM_OF_ROBOTS> m_JFlange;

public:
    // clang-format off
    //! Setter to update the current measurement data on the real hardware.
    /*!
     * @copydetails ContextManager::setRobotState(const Robot& robot, const franka::RobotState& robotState, const std::shared_ptr<franka_hw::ModelBase>& robotModel).
     */
    void setRobotData(const Robot& robot, const franka::RobotState& robotState,
        const std::shared_ptr<franka_hw::ModelBase>& robotModel);

    //! Setter to update the current simulated measurement data during simulation.
    /*!
     * @copydetails ContextManager::setRobotState(const Robot& robot, const moveit::core::RobotState& robotState, const std::shared_ptr<franka_hw::ModelBase>& robotModel, const std::array<Eigen::Matrix<double, 7, 1>, 4>& command).
     */
    void setRobotData(const Robot& robot, const moveit::core::RobotState& robotState,
        const std::shared_ptr<franka_hw::ModelBase>& robotModel,
        const std::array<Eigen::Matrix<double, 7, 1>, 4>& command);
    // clang-format on

    //! Thread-safe getter for \ref m_q.
    /*!
     * @param robot ID of the robot whose joint angles should be returned.
     * @return Joint angles in [rad].
     */
    Eigen::Matrix<double, 7, 1> getQ(const Robot& robot) const;

    //! Thread-safe getter for \ref m_qDot.
    /*!
     * See RobotDataContainer::getQ(const Robot& robot) const.
     */
    Eigen::Matrix<double, 7, 1> getQDot(const Robot& robot) const;

    //! Thread-safe getter for \ref m_qDes.
    /*!
     * See RobotDataContainer::getQ(const Robot& robot) const.
     */
    Eigen::Matrix<double, 7, 1> getQDes(const Robot& robot) const;

    //! Thread-safe getter for \ref m_qDotDes.
    /*!
     * See RobotDataContainer::getQ(const Robot& robot) const.
     */
    Eigen::Matrix<double, 7, 1> getQDotDes(const Robot& robot) const;

    //! Thread-safe getter for \ref m_qDDotDes.
    /*!
     * See RobotDataContainer::getQ(const Robot& robot) const.
     */
    Eigen::Matrix<double, 7, 1> getQDDotDes(const Robot& robot) const;

    //! Thread-safe getter for \ref m_wTrans.
    /*!
     * See RobotDataContainer::getQ(const Robot& robot) const.
     */
    Eigen::Vector3d getWTrans(const Robot& robot) const;

    //! Thread-safe getter for \ref m_wRot.
    /*!
     * See RobotDataContainer::getQ(const Robot& robot) const.
     */
    Eigen::Quaterniond getWRot(const Robot& robot) const;

    //! Thread-safe getter for \ref m_wDotTrans.
    /*!
     * See RobotDataContainer::getQ(const Robot& robot) const.
     */
    Eigen::Vector3d getWDotTrans(const Robot& robot) const;

    //! Thread-safe getter for \ref m_wDotRot.
    /*!
     * See RobotDataContainer::getQ(const Robot& robot) const.
     */
    Eigen::Vector3d getWDotRot(const Robot& robot) const;

    //! Thread-safe getter for \ref m_JFlange.
    /*!
     * See RobotDataContainer::getQ(const Robot& robot) const.
     */
    Eigen::Matrix<double, 6, 7> getJFlange(const Robot& robot) const;
};
} // namespace M2A::DualArm
