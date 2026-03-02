/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/context/ContextManager.hpp"
#include <utility>

//! Specialized constructor that starts logging.
M2A::DualArm::ContextManager::ContextManager(franka_hw::ModelBase&& frankaModel,
    const robot_model::RobotModelPtr& singleRobotModel, const robot_model::RobotModelPtr& dualRobotModel,
    const robot_model::RobotModelPtr& dualRobotModelEnv)
    : m_logger("dual_arm_logger", true, 3, "dual_arm_logger")
    , m_context(std::move(frankaModel), singleRobotModel, dualRobotModel, dualRobotModelEnv)
    , m_logFileRobotData(
          "robotData", "", "robotData", ".log", false, false, false, 10000 /* Buffer for ~10sec @ 1kHz */)
    , m_logFileLoggingData("logging", "", "loggingData", ".log", false, false, false, 10000)
{
    m_logger.addFile(&m_logFileRobotData);
    m_logger.addFile(&m_logFileLoggingData);
    // Initialize the logger - will start a separate thread.
    m_logger.initialize();
    broccoli::io::LoggerAction startAction(broccoli::io::LoggerAction::Type::LOG_START,
        "ArrayData " + broccoli::core::Time::currentTime().encodeToDateTimeString(true));
    m_logger.m_actionBuffer.push(startAction);
}

//! Specialized Destructor that stops logging.
M2A::DualArm::ContextManager::~ContextManager()
{
    broccoli::io::LoggerAction stopAction(broccoli::io::LoggerAction::Type::LOG_STOP);
    m_logger.m_actionBuffer.push(stopAction);
    m_logger.deInitialize();
}

//! Get the reference to the underlying context which is required for MotionPlanner initialization.
const M2A::DualArm::Context& M2A::DualArm::ContextManager::getContext() const { return m_context; }

//! Setter to update the current measurement data on the real hardware.
void M2A::DualArm::ContextManager::setRobotState(
    const Robot& robot, const franka::RobotState& robotState, const std::shared_ptr<franka_hw::ModelBase>& robotModel)
{
    m_context.setRobotDataContainer().setLogTime(broccoli::core::Time::currentTime());
    m_context.setRobotDataContainer().setRobotData(robot, robotState, robotModel);
    m_logFileRobotData.addNewDataToBuffer(m_context.getRobotDataContainer());
}

//! Setter to update the current simulated measurement data during simulation.
void M2A::DualArm::ContextManager::setRobotState(const Robot& robot, const moveit::core::RobotState& robotState,
    const std::shared_ptr<franka_hw::ModelBase>& robotModel, const std::array<Eigen::Matrix<double, 7, 1>, 4>& command)
{
    m_context.setRobotDataContainer().setLogTime(broccoli::core::Time::currentTime());
    m_context.setRobotDataContainer().setRobotData(robot, robotState, robotModel, command);
    m_logFileRobotData.addNewDataToBuffer(m_context.getRobotDataContainer());
}

//! Setter for the gripper state in both real robot and simulation.
void M2A::DualArm::ContextManager::setGripperState(const std::array<double, NUM_OF_ROBOTS>& width)
{
    for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
        m_context.setGripperDataContainer().m_gripperWidth.at(ii) = width.at(ii);
    }
}

//! Add an object to the environment model.
void M2A::DualArm::ContextManager::addCollisionObject(const Object& object)
{
    m_context.setEnvironmentModelContainer().addCollisionObject(object);
}

//! Set a pair for which no collision checks will be performed.
void M2A::DualArm::ContextManager::setAllowedCollisionInfo(
    const std::string& firstElement, const std::string& secondElement)
{
    m_context.setEnvironmentModelContainer().setAllowedCollisionInfo(firstElement, secondElement);
}

//! Logs the defined data in the LoggingDataContainer.
void M2A::DualArm::ContextManager::log(LoggingDataContainer::LogData&& logData)
{
    m_context.setLoggingDataContainer().setLogTime(broccoli::core::Time::currentTime());
    m_context.setLoggingDataContainer().setLogData(std::move(logData));
    m_logFileLoggingData.addNewDataToBuffer(m_context.getLoggingDataContainer());
}
