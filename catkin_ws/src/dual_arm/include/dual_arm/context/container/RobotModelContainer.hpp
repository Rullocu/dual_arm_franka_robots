/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/container/ContextContainer.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include <Eigen/Geometry>
#include <franka_gazebo/model_kdl.h>
#include <franka_hw/model_base.h>
#include <memory>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <optional>

namespace M2A::DualArm {
//! Context container for the kinematic and dynamic robot model.
/*!
 * This container only owns the robot models and therefore it is not logged. The container includes an instance of
 * MoveIt!'s RobotState class to e.g. calculate inverse kinematics. Further, the container owns a franka_hw::ModelBase.
 * This may be either a franka::Model (real robot) or a franka_gazebo::ModelKDL (simulation).
 * franka_hw::ModelBase:
 *  * franka_gazebo::ModelKDL inherits from franka_hw::ModelBase.
 *  * franka_hw::Model inherits from franka_hw::ModelBase and can be initialized with a franka::Model.
 *
 * Note that the RobotModelContainer stores a model of a single robot and the EnvironmentModelContainer stores a model
 * of a dual arm robot (i.e. a robot with twice the amount of DoFs). The reason for that is that the PlanningScene of
 * MoveIt! only allows to include one robot. Therefore, to realize collision checks between both robots, the dual arm
 * setup is represented as one "big" robot in the PlanningScene. The RobotModelContainer on the other side is used
 * for kinematics computations of a single arm etc. and therefore needs to represent one arm only.
 * However, to also compute kinematics for a dual arm setup (required by some MoveIt!-based planners), there also a
 * dual arm model stored: \ref m_singleRobotModel AND \ref m_dualRobotModel.
 */
class RobotModelContainer final : public ContextContainer {
public:
    //! Constructor for the motion planning threads that do not own a dynamic robot model, i.e. a franka_hw::ModelBase.
    /*!
     * @param [in] singleRobotModel Single robot model instance used to construct a RobotState for one arm.
     * @param [in] dualRobotModel Dual robot model instance used to construct a RobotState for two arms.
     */
    explicit RobotModelContainer(
        const robot_model::RobotModelPtr& singleRobotModel, const robot_model::RobotModelPtr& dualRobotModel);

    //! Constructor for the main thread that owns the dynamic robot model, i.e. the franka_hw::ModelBase.
    /*!
     * @param frankaModel Dynamic and kinematic robot model loaded of FCI or of Gazebo passed to RobotModelContainer.
     * @param [in] singleRobotModel Single robot model instance used to construct a RobotState for one arm.
     * @param [in] dualRobotModel Dual robot model instance used to construct a RobotState for two arms.
     */
    explicit RobotModelContainer(franka_hw::ModelBase&& frankaModel, const robot_model::RobotModelPtr& singleRobotModel,
        const robot_model::RobotModelPtr& dualRobotModel);

    //! Default destructor.
    ~RobotModelContainer() override = default;

    //! Delete copy constructor.
    RobotModelContainer(const RobotModelContainer& original) = delete;

    //! Copy assignment operator (**thread-safe**).
    /*!
     * Uses own mutex and mutex of the reference object to guarantee thread-safe copying of members.
     *
     * \param [in] reference Reference to reference object.
     * \return Pointer to this instance.
     */
    RobotModelContainer& operator=(const RobotModelContainer& reference);

private:
    //! Kinematic model for one robot based on MoveIt!.
    mutable moveit::core::RobotState m_singleRobotModel;

    //! Kinematic model of the two robots based on MoveIt!.
    mutable moveit::core::RobotState m_dualRobotModel;

    //! Kinematic and dynamic model of the robot load from the FCI (real robot) or loaded from Gazebo (simulation).
    /*!
     * The model is stored within a shared pointer so that it can be used by several threads. The shared pointer
     * itself is thread safe due to the access via the thread safe getters and setter of the ContextContainer class. The
     * franka::Model is not copyable.
     */
    std::shared_ptr<franka_hw::ModelBase> m_frankaModel;

public:
    //! Thread-safe getter for \ref m_frankaModel.
    std::shared_ptr<franka_hw::ModelBase> getFrankaModel() const;

    //! Thread-safe getter for the underlying moveit::core::RobotModel of the \ref m_singleRobotModel.
    robot_model::RobotModelConstPtr getSingleRobotModel() const;

    //! Thread-safe getter for the underlying moveit::core::RobotModel of the \ref m_dualRobotModel.
    robot_model::RobotModelConstPtr getDualRobotModel() const;

    //! Thread-safe calculation of the forward kinematics.
    /*!
     * \param [in] q Joint angles in [rad].
     * \return Homogenous transformation of the flange w.r.t. the robot's base corresponding to the provided angles.
     */
    Eigen::Isometry3d computeFK(const Eigen::Matrix<double, 7, 1>& q) const;

    //! Thread-safe calculation of the inverse kinematics.
    /*!
     * Tries to compute the inverse kinematics for a given pose. In case, it fails, the algorithm will update the
     * initial guess/seed for the configuration and to a retry. The maximum number of attempts can be set by the user.
     *
     * \param [in] pose Homogeneous transformation of the flange w.r.t. the robot's base.
     * \param [in] seed Pointer to the initial seed/guess for the IK solution; In case a nullptr is passed, the
     * current stored state within the \ref m_singleRobotModel is used as initial guess.
     * \param [in] validityChecker Callable object that determines whether a calculated IK solution is valid.
     * \return Joint angles in [rad] corresponding to the provided pose; Empty if IK can not be computed.
     */
    std::optional<Eigen::Matrix<double, 7, 1>> computeIK(const Eigen::Isometry3d& pose,
        const Eigen::Matrix<double, 7, 1>* const seed = nullptr,
        const moveit::core::GroupStateValidityCallbackFn& validityChecker
        = moveit::core::GroupStateValidityCallbackFn()) const;

    //! Getter for the gravity vector.
    /*!
     * @param q Joint angles in [rad].
     * @return Gravity force vector in [N].
     */
    Eigen::Matrix<double, 7, 1> getGravityVector(
        const Eigen::Matrix<double, 7, 1>& q, double endeffectorMass, const std::array<double, 3>& flangeToCom) const;
};
} // namespace M2A::DualArm
