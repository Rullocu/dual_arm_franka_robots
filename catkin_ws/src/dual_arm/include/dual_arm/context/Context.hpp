/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/container/EnvironmentModelContainer.hpp"
#include "dual_arm/context/container/GripperDataContainer.hpp"
#include "dual_arm/context/container/LoggingDataContainer.hpp"
#include "dual_arm/context/container/RobotDataContainer.hpp"
#include "dual_arm/context/container/RobotModelContainer.hpp"
#include <franka_hw/model_base.h>
#include <memory>

namespace M2A::DualArm {
//! Forward declaration of friend classes.
class ContextManager;
class MotionPlanner;

//! Class for the representation of the planning context.
/*!
 * Thread-safety of the individual containers is implemented within the containers themselves. The Context is
 * a wrapper around those context containers. Copying or copy assigning a context is not allowed. The
 * context has to be initialized by its specialized constructor that assigns a individual robot_model::RobotModel
 * for the EnvironmentModelContainer and the RobotModelContainer.
 * The context contains various containers with the necessary planning information. The whole context of the
 * main thread operating on the robot is managed by the ContextManager which is using the setters defined below
 * and which allows logging.
 */
class Context {
public:
    //! Constructor for the motion planning threads that do not own a dynamic robot model, i.e. a franka_hw::ModelBase.
    /*!
     * The Context and its containers have to be thread-safe. Therefore, each EnvironmentModelContainer and
     * RobotModelContainer required their own instance of a robot_model::RobotModel. Note that the RobotModelContainer
     * gets a robot model of a single robot so that the kinematics etc. can be computed for one robot. In contrast to
     * that, the EnvironmentModelContainer gets a model for a dual arm, i.e. a model for a robot with twice the amount
     * of DoFs. This is required as the PlanningScene in MoveIt! (which is used for distance computations) can only
     * deal with one robot (so the dual arm is combined into one "big" robot).
     *
     * @param singleRobotModel Kinematic robot model for a single robot required by the RobotModelContainer.
     * @param dualRobotModel Kinematic robot model for a dual robot required by the RobotModelContainer.
     * @param dualRobotModelEnv Kinematic robot model for a dual robot required by the EnvironmentModelContainer.
     */
    explicit Context(const robot_model::RobotModelPtr& singleRobotModel,
        const robot_model::RobotModelPtr& dualRobotModel, const robot_model::RobotModelPtr& dualRobotModelEnv);

    // clang-format off
    //! Constructor for the main thread that owns the dynamic robot model, i.e. the franka_hw::ModelBase.
    /*!
     * @copydetails Context::Context(const robot_model::RobotModelPtr& singleRobotModel, const robot_model::RobotModelPtr& dualRobotModel).
     *
     * On the real hardware, the dynamic FRANKA Model is loaded from the FCI at runtime and can not be copied.
     * Therefore, it gets stored in the RobotModelContainer of the Context of the main thread within a shared_ptr.
     * This shared_ptr gets copied into the RobotModelContainers of the MotionPlanners so that they can also access it.
     * In case of a simulation, the dynamic robot model is loaded from Gazebo.
     * franka_hw::ModelBase:
     *  * franka_gazebo::ModelKDL inherits from franka_hw::ModelBase.
     *  * franka_hw::Model inherits from franka_hw::ModelBase and can be initialized with a franka::Model.
     *
     * @param frankaModel Dynamic and kinematic robot model loaded of FCI or of Gazebo passed to RobotModelContainer.
     * @param singleRobotModel Kinematic robot model for a single robot required by the RobotModelContainer.
     * @param dualRobotModel Kinematic robot model for a dual robot required by the RobotModelContainer.
     * @param dualRobotModelEnv Kinematic robot model for a dual robot required by the EnvironmentModelContainer.
     */
    explicit Context(franka_hw::ModelBase&& frankaModel, const robot_model::RobotModelPtr& singleRobotModel,
                     const robot_model::RobotModelPtr& dualRobotModel, const robot_model::RobotModelPtr& dualRobotModelEnv);
    // clang-format on

    //! Default destructor.
    ~Context() = default;

    //! Delete copy constructor.
    Context(const Context& other) = delete;

    //! Delete copy assignment operator.
    /*!
     * Copy assignment should only happen by directly accessing the subcontainers which have implemented the
     * correct functionality (deep copying the element). Copy assignment of whole containers is expensive and only
     * happens e.g. during updating the context snapshots of the motion planner threads.
     */
    Context& operator=(const Context& rhs) = delete;

private:
    //! Container to store the information about the current gripper state.
    GripperDataContainer m_gripperDataContainer;
    //! Container to store the information of the sensor data.
    RobotDataContainer m_robotDataContainer;
    //! Container to store the information of the sensor data.
    RobotModelContainer m_robotModelContainer;
    //! Container to store the information of the current environment.
    /*!
     * The framework supports different environment modeling approaches. E.g. environment modeling based on the MoveIt!
     * provided PlanningScene that uses boxes, cylinders etc. and uses FCL as a collision detector. Another approach is
     * to use the SSV library within broccoli. Thus, this container is generated a runtime based on the user-select
     * environment modeling approach in the PlannerConfig.
     */
    std::unique_ptr<EnvironmentModelContainer> m_environmentModelContainer;
    //! Container to store the user-defined logging data.
    LoggingDataContainer m_loggingDataContainer;

public:
    //! Getter of \ref m_gripperDataContainer.
    const GripperDataContainer& getGripperDataContainer() const;
    //! Getter of \ref m_robotDataContainer.
    const RobotDataContainer& getRobotDataContainer() const;
    //! Getter of \ref m_robotModelContainer.
    const RobotModelContainer& getRobotModelContainer() const;
    //! Getter of \ref m_environmentModelContainer.
    const EnvironmentModelContainer& getEnvironmentModelContainer() const;
    //! Getter of \ref m_loggingDataContainer.
    const LoggingDataContainer& getLoggingDataContainer() const;

private:
    //! Setter of \ref m_gripperDataContainer.
    GripperDataContainer& setGripperDataContainer();
    //! Setter of \ref m_robotDataContainer.
    RobotDataContainer& setRobotDataContainer();
    //! Setter of \ref m_robotModelContainer.
    RobotModelContainer& setRobotModelContainer();
    //! Setter of \ref m_environmentModelContainer.
    EnvironmentModelContainer& setEnvironmentModelContainer();
    //! Setter of \ref m_loggingDataContainer.
    LoggingDataContainer& setLoggingDataContainer();

    //! The Context may only be changed by the ContextManager which is responsible for logging the planning information.
    friend class ContextManager;

    //! Each MotionPlanner has its Context snapshot which it needs to synchronize with the main Context and to plan.
    friend class MotionPlanner;
};
} // namespace M2A::DualArm
