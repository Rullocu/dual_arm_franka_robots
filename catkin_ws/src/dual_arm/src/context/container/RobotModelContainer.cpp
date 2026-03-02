/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/context/container/RobotModelContainer.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <array>
#include <franka_gazebo/model_kdl.h>
#include <franka_hw/model.h>

//! Constructor for the motion planning threads that do not own a dynamic robot model, i.e. a franka_hw::ModelBase.
M2A::DualArm::RobotModelContainer::RobotModelContainer(
    const robot_model::RobotModelPtr& singleRobotModel, const robot_model::RobotModelPtr& dualRobotModel)
    : ContextContainer("RobotModel")
    , m_singleRobotModel{ singleRobotModel }
    , m_dualRobotModel{ dualRobotModel }
    , m_frankaModel{ nullptr }
{
    // Initialize robot states.
    m_singleRobotModel.setToDefaultValues();
    m_dualRobotModel.setToDefaultValues();
}

//! Constructor for the main thread that owns the dynamic robot model, i.e. the franka_hw::ModelBase.
M2A::DualArm::RobotModelContainer::RobotModelContainer(franka_hw::ModelBase&& frankaModel,
    const robot_model::RobotModelPtr& singleRobotModel, const robot_model::RobotModelPtr& dualRobotModel)
    : ContextContainer{ "RobotModel" }
    , m_singleRobotModel{ singleRobotModel }
    , m_dualRobotModel{ dualRobotModel }
    , m_frankaModel{ nullptr }
{
    // Convert frankaModel either to franka_gazebo::ModelKDL or to franka::Model.
    try {
        franka_hw::Model&& tmp = std::move(dynamic_cast<franka_hw::Model&>(frankaModel));
        m_frankaModel = std::make_shared<franka_hw::Model>(std::move(tmp));
    } catch (const std::bad_cast& error) {
        franka_gazebo::ModelKDL&& tmp = std::move(dynamic_cast<franka_gazebo::ModelKDL&>(frankaModel));
        m_frankaModel.reset(new franka_gazebo::ModelKDL(tmp));
    }
    // Initialize robot states.
    m_singleRobotModel.setToDefaultValues();
    m_dualRobotModel.setToDefaultValues();
}

//! Copy assignment operator (**thread-safe**).
M2A::DualArm::RobotModelContainer& M2A::DualArm::RobotModelContainer::operator=(const RobotModelContainer& reference)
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
    // The shared pointer gets only copied as the franka::Model is not copyable.
    m_frankaModel = reference.m_frankaModel;
    m_singleRobotModel = reference.m_singleRobotModel;
    m_dualRobotModel = reference.m_dualRobotModel;
    // Unlock reference object and ourselves
    pthread_rwlock_unlock(&reference.m_mutex);
    pthread_rwlock_unlock(&m_mutex);
    return *this;
}

//! Thread-safe getter for \ref m_frankaModel.
std::shared_ptr<franka_hw::ModelBase> M2A::DualArm::RobotModelContainer::RobotModelContainer::getFrankaModel() const
{
    return getProtectedData<std::shared_ptr<franka_hw::ModelBase>>(&m_frankaModel);
}

//! Thread-safe getter for the underlying moveit::core::RobotModel of the \ref m_singleRobotModel.
robot_model::RobotModelConstPtr M2A::DualArm::RobotModelContainer::getSingleRobotModel() const
{
    return getProtectedData<robot_model::RobotModelConstPtr>(&m_singleRobotModel.getRobotModel());
}

//! Thread-safe getter for the underlying moveit::core::RobotModel of the \ref m_dualRobotModel.
robot_model::RobotModelConstPtr M2A::DualArm::RobotModelContainer::getDualRobotModel() const
{
    return getProtectedData<robot_model::RobotModelConstPtr>(&m_dualRobotModel.getRobotModel());
}

//! Thread-safe calculation of the forward kinematics.
Eigen::Isometry3d M2A::DualArm::RobotModelContainer::computeFK(const Eigen::Matrix<double, 7, 1>& q) const
{
    pthread_rwlock_wrlock(&m_mutex);
    m_singleRobotModel.setJointGroupPositions(PlannerConfig::get().m_planningGroupPrefix, q);
    m_singleRobotModel.updateLinkTransforms();
    Eigen::Isometry3d temp = m_singleRobotModel.getGlobalLinkTransform(
        PlannerConfig::get().m_planningGroupPrefix + PlannerConfig::get().m_planningLinkSuffix);
    pthread_rwlock_unlock(&m_mutex);
    return temp;
}

//! Thread-safe calculation of the inverse kinematics.
std::optional<Eigen::Matrix<double, 7, 1>> M2A::DualArm::RobotModelContainer::computeIK(const Eigen::Isometry3d& pose,
    const Eigen::Matrix<double, 7, 1>* const seed,
    const moveit::core::GroupStateValidityCallbackFn& validityChecker) const
{
    pthread_rwlock_wrlock(&m_mutex);
    for (size_t ikAttempt = 0; ikAttempt < PlannerConfig::get().m_maxIkAttempts; ++ikAttempt) {
        // Set the user-defined initial seed, in case it was selected. In case no seed was chosen, or in case the first
        // IK attempt failed, a random initial seed is chosen.
        Eigen::Matrix<double, 7, 1> initialSeed
            = ((seed != nullptr) && (ikAttempt == 0)) ? *seed : M_PI * Eigen::Matrix<double, 7, 1>::Random();
        m_singleRobotModel.setJointGroupPositions(PlannerConfig::get().m_planningGroupPrefix, initialSeed);
        m_singleRobotModel.setJointGroupVelocities(
            PlannerConfig::get().m_planningGroupPrefix, Eigen::Matrix<double, 7, 1>::Zero());
        m_singleRobotModel.update();
        // Try to solve the IK.
        if (m_singleRobotModel.setFromIK(
                m_singleRobotModel.getJointModelGroup(PlannerConfig::get().m_planningGroupPrefix), pose,
                PlannerConfig::get().m_maxIkSolvingTime, validityChecker)) {
            m_singleRobotModel.updateLinkTransforms();
            Eigen::VectorXd angles;
            m_singleRobotModel.copyJointGroupPositions(PlannerConfig::get().m_planningGroupPrefix, angles);
            pthread_rwlock_unlock(&m_mutex);
            return angles;
        }
    }
    pthread_rwlock_unlock(&m_mutex);
    return std::nullopt;
}

//! Getter for the gravity vector.
Eigen::Matrix<double, 7, 1> M2A::DualArm::RobotModelContainer::getGravityVector(
    const Eigen::Matrix<double, 7, 1>& q, double endeffectorMass, const std::array<double, 3>& flangeToCom) const
{
    return stdArray2Eigen(m_frankaModel->gravity(eigen2stdArray(q), endeffectorMass, flangeToCom, { 0, 0, -9.81 }));
}
