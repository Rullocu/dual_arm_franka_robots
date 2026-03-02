/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/context/container/RobotDataContainer.hpp"

//! Default constructor.
M2A::DualArm::RobotDataContainer::RobotDataContainer()
    : ContextContainer("RobotData")
    , m_q{ { Eigen::Matrix<double, 7, 1>::Zero(), Eigen::Matrix<double, 7, 1>::Zero() } }
    , m_qDot{ { Eigen::Matrix<double, 7, 1>::Zero(), Eigen::Matrix<double, 7, 1>::Zero() } }
    , m_qDes{ { Eigen::Matrix<double, 7, 1>::Zero(), Eigen::Matrix<double, 7, 1>::Zero() } }
    , m_qDotDes{ { Eigen::Matrix<double, 7, 1>::Zero(), Eigen::Matrix<double, 7, 1>::Zero() } }
    , m_qDDotDes{ { Eigen::Matrix<double, 7, 1>::Zero(), Eigen::Matrix<double, 7, 1>::Zero() } }
    , m_wTrans{ { Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() } }
    , m_wRot{ { Eigen::Quaterniond{ 0, 0, 0, 0 }, Eigen::Quaterniond{ 0, 0, 0, 0 } } }
    , m_wDotTrans{ { Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() } }
    , m_wDotRot{ { Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() } }
    , m_JFlange{ { Eigen::Matrix<double, 6, 7>::Zero(), Eigen::Matrix<double, 6, 7>::Zero() } }
{
}

//! Copy constructor (internal) (**not** thread-safe -> should only be called by the thread-safe wrapper)
M2A::DualArm::RobotDataContainer::RobotDataContainer(const RobotDataContainer& original, const int& /*unused*/)
    : ContextContainer(original)
    , m_q{ original.m_q }
    , m_qDot{ original.m_qDot }
    , m_qDes{ original.m_qDes }
    , m_qDotDes{ original.m_qDotDes }
    , m_qDDotDes{ original.m_qDDotDes }
    , m_wTrans{ original.m_wTrans }
    , m_wRot{ original.m_wRot }
    , m_wDotTrans{ original.m_wDotTrans }
    , m_wDotRot{ original.m_wDotRot }
    , m_JFlange{ original.m_JFlange }
{
}

//! Copy constructor (wrapper) (**thread-safe**)
M2A::DualArm::RobotDataContainer::RobotDataContainer(const RobotDataContainer& original)
    : RobotDataContainer(original,
        pthread_rwlock_rdlock(
            &original.m_mutex) /* <- lock mutex of original object first (for reading since also using "const") */)
{
    pthread_rwlock_unlock(
        &original.m_mutex); // Unlock mutex of original object after internal (protected) constructor has been called
}

//! Copy assignment operator (**thread-safe**).
M2A::DualArm::RobotDataContainer& M2A::DualArm::RobotDataContainer::operator=(const RobotDataContainer& reference)
{
    // Avoid self-assignment.
    if (this == &reference) {
        return *this;
    }
    // Try to lock ourselves and reference (while avoiding deadlocks).
    while (true) {
        // Lock ourselves for writing (blocking).
        pthread_rwlock_wrlock(&m_mutex);
        if (pthread_rwlock_tryrdlock(&reference.m_mutex) == 0) {
            // Try to lock reference for reading. Success -> stop spinning.
            break;
        }
        {
            // Fail ->  Unlock ourselves to allow other threads to access us and thus resolve possible deadlocks.
            pthread_rwlock_unlock(&m_mutex);
        }
    }
    // Copy data.
    ContextContainer::operator=(reference);
    // Copy other data members (also required for logging).
    m_q = reference.m_q;
    m_qDot = reference.m_qDot;
    m_qDes = reference.m_qDes;
    m_qDotDes = reference.m_qDotDes;
    m_qDDotDes = reference.m_qDDotDes;
    m_wTrans = reference.m_wTrans;
    m_wRot = reference.m_wRot;
    m_wDotTrans = reference.m_wDotTrans;
    m_wDotRot = reference.m_wDotRot;
    m_JFlange = reference.m_JFlange;
    // Unlock reference object and ourselves
    pthread_rwlock_unlock(&reference.m_mutex);
    pthread_rwlock_unlock(&m_mutex);
    return *this;
}

//! Encode snapshot of current member data to log stream.
void M2A::DualArm::RobotDataContainer::encodeTimeDataToLogStream(broccoli::io::ColumnBasedLogStream& stream) const
{
    pthread_rwlock_rdlock(&m_mutex);
    stream.addData(m_version, "version");
    stream.addData(m_q, "q");
    stream.addData(m_qDot, "qDot");
    stream.addData(m_qDes, "qDes");
    stream.addData(m_qDotDes, "qDotDes");
    stream.addData(m_qDDotDes, "qDDotDes");
    stream.addData(m_wTrans, "wTrans");
    stream.addData(m_wRot, "wRot");
    stream.addData(m_wDotTrans, "wDotTrans");
    stream.addData(m_wDotRot, "wDotRot");
    stream.addData(m_JFlange, "JFlange");
    pthread_rwlock_unlock(&m_mutex);
}

//! Setter to update the current measurement data on the real hardware.
void M2A::DualArm::RobotDataContainer::setRobotData(
    const Robot& robot, const franka::RobotState& robotState, const std::shared_ptr<franka_hw::ModelBase>& robotModel)
{
    // Lock protected memory for write.
    pthread_rwlock_wrlock(&m_mutex);
    // Change version.
    m_version++;
    m_lastVersionChange = m_containerTime;
    // Get the commanded values.
    m_qDes.at(robot) = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(robotState.q_d.data());
    m_qDotDes.at(robot) = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(robotState.dq_d.data());
    m_qDDotDes.at(robot) = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(robotState.ddq_d.data());
    // Get the measured values.
    m_q.at(robot) = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(robotState.q.data());
    m_qDot.at(robot) = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(robotState.dq.data());
    // Transformation of flange frame w.r.t. base frame.
    Eigen::Isometry3d flangePoseInBaseFrame(
        Eigen::Matrix4d::Map(robotModel->pose(franka::Frame::kFlange, robotState).data()));
    m_wTrans.at(robot) = flangePoseInBaseFrame.translation();
    m_wRot.at(robot) = flangePoseInBaseFrame.linear();
    m_JFlange.at(robot)
        = Eigen::Map<Eigen::Matrix<double, 6, 7>>(robotModel->zeroJacobian(franka::Frame::kFlange, robotState).data());
    // Twist of the flange w.r.t. the base frame.
    Eigen::Matrix<double, 6, 1> flangeVelocity = m_JFlange.at(robot) * m_qDot.at(robot);
    m_wDotTrans.at(robot) = flangeVelocity.head(3);
    m_wDotRot.at(robot) = flangeVelocity.tail(3);
    // Unlock protected memory.
    pthread_rwlock_unlock(&m_mutex);
}

//! Setter to update the current simulated measurement data during simulation.
void M2A::DualArm::RobotDataContainer::setRobotData(const Robot& robot, const moveit::core::RobotState& robotState,
    const std::shared_ptr<franka_hw::ModelBase>& /*robotModel*/,
    const std::array<Eigen::Matrix<double, 7, 1>, 4>& command)
{
    // Lock protected memory for write.
    pthread_rwlock_wrlock(&m_mutex);
    // Change version.
    m_version++;
    m_lastVersionChange = m_containerTime;
    // Get the commanded values.
    m_qDes.at(robot) = command.at(0);
    m_qDotDes.at(robot) = command.at(1);
    m_qDDotDes.at(robot) = command.at(2);
    // Get the measured values.
    Eigen::VectorXd q;
    robotState.copyJointGroupPositions(PlannerConfig::get().m_planningGroupPrefix, q);
    m_q.at(robot) = q;
    Eigen::VectorXd qDot;
    robotState.copyJointGroupVelocities(PlannerConfig::get().m_planningGroupPrefix, qDot);
    m_qDot.at(robot) = qDot;
    // Transformation of flange frame w.r.t. base frame.
    m_wTrans.at(robot) = robotState
                             .getGlobalLinkTransform(
                                 PlannerConfig::get().m_planningGroupPrefix + PlannerConfig::get().m_planningLinkSuffix)
                             .translation();
    m_wRot.at(robot) = robotState
                           .getGlobalLinkTransform(
                               PlannerConfig::get().m_planningGroupPrefix + PlannerConfig::get().m_planningLinkSuffix)
                           .linear();
    m_JFlange.at(robot) = robotState.getJacobian(
        robotState.getRobotModel()->getJointModelGroup(PlannerConfig::get().m_planningGroupPrefix));
    // Twist of the flange w.r.t. the base frame.
    Eigen::Matrix<double, 6, 1> flangeVelocity = m_JFlange.at(robot) * m_qDot.at(robot);
    m_wDotTrans.at(robot) = flangeVelocity.head(3);
    m_wDotRot.at(robot) = flangeVelocity.tail(3);
    // Unlock protected memory.
    pthread_rwlock_unlock(&m_mutex);
}

//! Thread-safe getter for \ref m_q.
Eigen::Matrix<double, 7, 1> M2A::DualArm::RobotDataContainer::getQ(const Robot& robot) const
{
    return getProtectedData<Eigen::Matrix<double, 7, 1>>(&m_q.at(robot));
}

//! Thread-safe getter for \ref m_qDot.
Eigen::Matrix<double, 7, 1> M2A::DualArm::RobotDataContainer::getQDot(const Robot& robot) const
{
    return getProtectedData<Eigen::Matrix<double, 7, 1>>(&m_qDot.at(robot));
}

//! Thread-safe getter for \ref m_qDes.
Eigen::Matrix<double, 7, 1> M2A::DualArm::RobotDataContainer::getQDes(const Robot& robot) const
{
    return getProtectedData<Eigen::Matrix<double, 7, 1>>(&m_qDes.at(robot));
}

//! Thread-safe getter for \ref m_qDotDes.
Eigen::Matrix<double, 7, 1> M2A::DualArm::RobotDataContainer::getQDotDes(const Robot& robot) const
{
    return getProtectedData<Eigen::Matrix<double, 7, 1>>(&m_qDotDes.at(robot));
}

//! Thread-safe getter for \ref m_qDDotDes.
Eigen::Matrix<double, 7, 1> M2A::DualArm::RobotDataContainer::getQDDotDes(const Robot& robot) const
{
    return getProtectedData<Eigen::Matrix<double, 7, 1>>(&m_qDDotDes.at(robot));
}

//! Thread-safe getter for \ref m_wTrans.
Eigen::Vector3d M2A::DualArm::RobotDataContainer::getWTrans(const Robot& robot) const
{
    return getProtectedData<Eigen::Vector3d>(&m_wTrans.at(robot));
}

//! Thread-safe getter for \ref m_wRot.
Eigen::Quaterniond M2A::DualArm::RobotDataContainer::getWRot(const Robot& robot) const
{
    return getProtectedData<Eigen::Quaterniond>(&m_wRot.at(robot));
}

//! Thread-safe getter for \ref m_wDotTrans.
Eigen::Vector3d M2A::DualArm::RobotDataContainer::getWDotTrans(const Robot& robot) const
{
    return getProtectedData<Eigen::Vector3d>(&m_wDotTrans.at(robot));
}

//! Thread-safe getter for \ref m_wDotRot.
Eigen::Vector3d M2A::DualArm::RobotDataContainer::getWDotRot(const Robot& robot) const
{
    return getProtectedData<Eigen::Vector3d>(&m_wDotRot.at(robot));
}

//! Thread-safe getter of the \ref m_flangeJacobian.
Eigen::Matrix<double, 6, 7> M2A::DualArm::RobotDataContainer::getJFlange(const Robot& robot) const
{
    return getProtectedData<Eigen::Matrix<double, 6, 7>>(&m_JFlange.at(robot));
}
