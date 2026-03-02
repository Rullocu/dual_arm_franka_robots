/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/container/EnvironmentModelContainer.hpp"
#include "dual_arm/context/container/RobotModelContainer.hpp"
#include "dual_arm/environment/Object.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include <Eigen/Core>
#include <tuple>
#include <vector>

namespace M2A::DualArm {
//! Context container for the environment model.
/*!
 * The framework supports different approaches for environment modeling, e.g. PlanningSceneContainer or
 * SSVSceneContainer. Each of the approaches has to provide the public interface defined by the
 * EnvironmentModelContainer, e.g. isValid(...) checks.
 *
 * This container is based on the planning_scene::PlanningScene of MoveIt!. The environment model, i.e. the planning
 * scene, is stored within the shared pointer \ref m_environmentModel. The functions on the shared pointer (get(),
 * reset()) are thread safe. However, calling member functions on the managed object are not. Thus, the operations on
 * the planning scene are implemented within this container - protected by the mutex. The PlanningScene interface of
 * MoveIt! does not provided a deep copy operation for the objects (e.g. RobotModelPtr). Thus the copy constructor is
 * deleted and the copy assignment operator is more sophisticated.
 * Each thread has a RobotDataContainer with the current MEASUREMENT of the robot. Thus the RobotDataContainer ALWAYS
 * represents the REAL ROBOT. In contrast to that, the moveit::core::RobotState that is stored within this \ref
 * m_environmentModel (planning_scene::PlanningScene) is used to simulate robot motions/configurations (e.g. during
 * sampling waypoints of the path). Thus the robot state within the PlanningSceneContainer does NOT correspond to the
 * real robot, but to a SIMULATED ROBOT.
 *
 * Note that the RobotModelContainer stores a model of a single robot and the PlanningSceneContainer stores a model
 * of a dual arm robot (i.e. a robot with twice the amount of DoFs). The reason for that is that the PlanningScene of
 * MoveIt! only allows to include one robot. Therefore, to realize collision checks between both robots, the dual arm
 * setup is represented as one "big" robot in the PlanningScene.
 */
class PlanningSceneContainer final : public EnvironmentModelContainer {
public:
    //! Specialized constructor.
    /*!
     * The PlanningSceneContainer gets ONE RobotModel for BOTH robots (see detailed description of
     * PlanningSceneContainer).
     *
     * \param [in] dualRobotModel robot_model::RobotModel for the \ref m_environmentModel.
     */
    explicit PlanningSceneContainer(const robot_model::RobotModelPtr& dualRobotModel);

    //! Virtual destructor.
    ~PlanningSceneContainer() override = default;

    //! Delete copy constructor.
    /*!
     * @copydetails EnvironmentModelContainer::EnvironmentModelContainer(const EnvironmentModelContainer& other).
     */
    PlanningSceneContainer(const PlanningSceneContainer& original) = delete;

private:
    //! Copy assignment operator (**not thread-safe**, as accessed by base class copy assignment operator only).
    /*!
     * Called by the overwritten copy assignment operator of the base class. See detailed documentation there.
     * Private, as a copy assignment always happens by accessing the copy assignment operator of the base class which
     * is overwritten.
     *
     * Performs a deep copy of the elements within the planning scene.
     *
     * @param rhs Reference to original object.
     * @return Existing object to assign to.
     */
    PlanningSceneContainer& operator=(const PlanningSceneContainer& rhs);

public:
    //! **Virtual** and **thread-safe** copy assignment operator of the base class.
    /*!
     * @copydetails EnvironmentModelContainer::operator=(const EnvironmentModelContainer& rhs).
     *
     * Uses own mutex and mutex of the reference object to guarantee thread-safe copying of members.
     */
    PlanningSceneContainer& operator=(const EnvironmentModelContainer& rhs) override;

    // clang-format off
    //! Thread-safe collision checking for specific joint configurations.
    /*!
     * @copydetails EnvironmentModelContainer::isValid(const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs) const.
     */
    bool isValid(const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs) const override;

    //! Thread-safe collision checking for a specific robot with only the environment and WITHOUT the second robot.
    /*!
     * @copydetails EnvironmentModelContainer::isValid(const Robot& robot, const Eigen::Matrix<double, 7, 1>& q) const.
     */
    bool isValid(const Robot& robot, const Eigen::Matrix<double, 7, 1>& q) const override;

    //! Thread-safe collision checking for specific task space poses.
    /*!
     * @copydetails EnvironmentModelContainer::isValid(const std::array<Eigen::Isometry3d, NUM_OF_ROBOTS>& poses, const RobotModelContainer& robModel) const.
     */
    virtual bool isValid(const std::array<Eigen::Isometry3d, NUM_OF_ROBOTS>& poses, const RobotModelContainer& robModel) const override;

    //! Thread-safe collision checking for a task space pose only with the environment and WITHOUT the second robot.
    /*!
     * @copydetails EnvironmentModelContainer::isValid(const Robot& robot, const Eigen::Isometry3d& w, const RobotModelContainer& robModel) const.
     */
    bool isValid(const Robot& robot, const Eigen::Isometry3d& w, const RobotModelContainer& robModel) const override;

    //! Thread-safe adding an object to the environment model.
    /*!
     * @copydetails EnvironmentModelContainer::addCollisionObject(const Object& object).
     */
    void addCollisionObject(const Object& object) override;

    //! Get the underlying planning scene.
    /*!
     * @copydetails EnvironmentModelContainer::getPlanningScene() const.
     */
    std::shared_ptr<const planning_scene::PlanningScene> getPlanningScene() const override;

    //! Get the environment model as a ROS message.
    /*!
     * @copydetails EnvironmentModelContainer::getEnvironmentMessage(const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs, const std::array<double, NUM_OF_ROBOTS>& gripperWidth) const.
     */
    std::variant<moveit_msgs::PlanningScene, visualization_msgs::MarkerArray> getEnvironmentMessage(
            const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs,
            const std::array<double, NUM_OF_ROBOTS>& gripperWidth) const override;

    //! Thread-safe setter for the allowed collision matrix.
    /*!
     * @copydetails EnvironmentModelContainer::setAllowedCollisionInfo(const std::string& firstElement, const std::string& secondElement).
     */
    void setAllowedCollisionInfo(const std::string& firstElement, const std::string& secondElement) override;

    //! Disable robot-to-robot collision checks.
    /*!
     * @copydetails EnvironmentModelContainer::setAllowedCollisionInfo(const Robot& robot) const.
     */
    void setAllowedCollisionInfo(const Robot& robot) const override;

    //! Set the allowed collision matrix.
    /*!
     * @copydetails EnvironmentModelContainer::resetAllowedCollisionInfo() const.
     */
    void resetAllowedCollisionInfo() const override;
    // clang-format on

private:
    //! Container holding the planning_scene::PlanningScene.
    /*!
     * It is stored within a shared pointer as some interfaces of MoveIt! like the PlanningPipeline require a
     * shared_ptr as input for the generatePlan(...) functionality.
     * The planning_scene::PlanningScene class has moveit::core::RobotModel and moveit::core::RobotState as
     * private members. Thus, a planning scene should never be copied as copying/cloning a planning scene is not
     * thread safe and will result in several objects holding the same pointer to a moveit::core::RobotModel.
     */
    std::shared_ptr<planning_scene::PlanningScene> m_environmentModel;

    //! Storage for an allowed collision matrix.
    /*!
     * @copydetails EnvironmentModelContainer::resetAllowedCollisionInfo() const.
     *
     * This data member stores the "allowed collision information" which is used to reset the allowed collision matrix.
     */
    mutable collision_detection::AllowedCollisionMatrix m_allowedCollisionInfoStorage;

    //! Disable collision checks for a given robot (not thread-safe).
    /*!
     * @copydetails PlanningSceneContainer::setAllowedCollisionInfo(const Robot& robot) const.
     *
     * This is non-thread-safe implementation called from within the member functions.
     */
    void setAllowedCollisionInfoNotThreadSafe(const Robot& robot) const;

    //! Debug print out (not thread-safe).
    /*!
     * Prints either the collision or distance debug information.
     */
    void printDebugInfoNotThreadSafe() const;

    //! Collision computation with console output (not thread-safe).
    /*!
     * Computes detailed collision information and prints it to the console.
     */
    void printCollisionInfoNotThreadSafe() const;

    //! Distance computation with console output (not thread-safe).
    /*!
     * Computes distance information and prints it to the console.
     */
    void printDistanceInfoNotThreadSafe() const;
};
} // namespace M2A::DualArm
