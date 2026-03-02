/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */
#pragma once

#include "dual_arm/context/Context.hpp"
#include "dual_arm/context/container/LoggingDataContainer.hpp"
#include "dual_arm/context/container/RobotDataContainer.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <broccoli/io/logging/LogFile.hpp>
#include <broccoli/io/logging/Logger.hpp>
#include <franka/robot_state.h>
#include <franka_hw/model_base.h>
#include <memory>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>

namespace M2A::DualArm {
//! Manager class for the planning context.
/*!
 * Setting content to the Context (e.g. adding a collision object) is always done by the ContextManager for logging
 * reasons (see \ref m_logger). The containers are under version control and for each container there is a logfile. Log
 * data is only written, when the content of a container has changed which is detected by the container version
 * (see ContextContainer). The ContextManager manages the Context in the main thread of the application. The other
 * Contexts, which live inside the motion planning threads, are not wrapped with a ContextManager as logging is not
 * required. These Contexts in the MotionPlanners are a snapshot of the Context in the main thread.
 */
class ContextManager {
public:
    //! Specialized constructor that starts logging.
    /*!
     * \param [in] frankaModel Dynamic and kinematic robot model provided by FRANKA FCI or Gazebo.
     * \param [in] singleRobotModel Single robot model for the RobotModelContainer.
     * \param [in] dualRobotModel Dual robot model for the RobotModelContainer.
     * \param [in] dualRobotModelEnv Dual robot model for the EnvironmentModelContainer.
     */
    explicit ContextManager(franka_hw::ModelBase&& frankaModel, const robot_model::RobotModelPtr& singleRobotModel,
        const robot_model::RobotModelPtr& dualRobotModel, const robot_model::RobotModelPtr& dualRobotModelEnv);

    //! Specialized Destructor that stops logging.
    ~ContextManager();

    //! Delete copy constructor.
    ContextManager(const ContextManager& other) = delete;

    //! Delete copy assignment operator.
    ContextManager& operator=(const ContextManager& rhs) = delete;

    //! Get the reference to the underlying context which is required for MotionPlanner initialization.
    const Context& getContext() const;

    //! Setter to update the current measurement data on the real hardware.
    /*!
     * @param robot ID of the robot whose robot state is set.
     * @param robotState Corresponding robot state.
     * @param robotModel Robot model to get the Jacobian etc.
     */
    void setRobotState(const Robot& robot, const franka::RobotState& robotState,
        const std::shared_ptr<franka_hw::ModelBase>& robotModel);

    //! Setter to update the current simulated measurement data during simulation.
    /*!
     * This function is used when not connected to the real robot. Note that on the real robot, the franka::RobotState
     * already includes the commanded values for q, qDot, qDDot and tau. In simulation, however, we use the
     * moveit::core::RobotState to communicate the current robot state which does not included the commanded values.
     * Therefore, they are provided with additional input parameters.
     *
     * @param robot ID of the robot whose robot state is set.
     * @param robotState Corresponding robot state.
     * @param robotModel Robot model to get the Jacobian etc.
     * @param command Desired q, qDot, qDDot and tau.
     */
    void setRobotState(const Robot& robot, const moveit::core::RobotState& robotState,
        const std::shared_ptr<franka_hw::ModelBase>& robotModel,
        const std::array<Eigen::Matrix<double, 7, 1>, 4>& command);

    //! Setter for the gripper state in both real robot and simulation.
    /*!
     * \param [in] width Current width of the grippers.
     */
    void setGripperState(const std::array<double, NUM_OF_ROBOTS>& width);

    //! Add an object to the environment model.
    /*!
     * @param object Collision object to be added.
     */
    void addCollisionObject(const Object& object);

    //! Set a pair for which no collision checks will be performed.
    /*!
     * @param firstElement Name of the first element.
     * @param secondElement Name of the second element. If secondElement == "all", any collisions are allowed for the
     * first Element.
     */
    void setAllowedCollisionInfo(const std::string& firstElement, const std::string& secondElement);

    //! Logs the defined data in the LoggingDataContainer.
    /*!
     * Update the LoggingDataContainer::LogData according to your requirement.
     *
     * @param logData Data to be logged.
     */
    void log(LoggingDataContainer::LogData&& logData);

private:
    //! Logger for communicated data, planning context etc. that runs in a background thread.
    broccoli::io::Logger m_logger;

    //! Planning context.
    Context m_context;

    //! Logfile for sensor data.
    broccoli::io::LogFile<RobotDataContainer> m_logFileRobotData;

    //! Logfile for logging data.
    broccoli::io::LogFile<LoggingDataContainer> m_logFileLoggingData;
};
} // namespace M2A::DualArm
