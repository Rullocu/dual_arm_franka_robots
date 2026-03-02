/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/context/container/ContextContainer.hpp"
#include "dual_arm/context/container/RobotModelContainer.hpp"
#include "dual_arm/environment/Object.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <Eigen/Core>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit_msgs/PlanningScene.h>
#include <tuple>
#include <variant>
#include <vector>
#include <visualization_msgs/MarkerArray.h>

namespace M2A::DualArm {
//! Base class that defines the interface for environment modeling containers.
/*!
 * The framework supports different approaches for environment modeling, e.g. PlanningSceneContainer or
 * SSVSceneContainer. Each of the approaches has to provide the public interface defined by the
 * EnvironmentModelContainer, e.g. isValid(...) checks.
 */
class EnvironmentModelContainer : public ContextContainer {
public:
    //! Specialized constructor.
    explicit EnvironmentModelContainer();

    //! Virtual destructor.
    ~EnvironmentModelContainer() override = default;

    //! Delete copy constructor.
    /*!
     * The EnvironmentModelContainer classes, among other, manage dynamically allocated memories. Therefore, they are
     * associated with distinct robot models during their initialization within the constructor (see SSVSceneContainer
     * or PlanningSceneContainer). Thus, generating a new EnvironmentModelContainer that accesses the same robot models
     * etc. is not valid.
     *
     * @param other Reference to other object.
     */
    EnvironmentModelContainer(const EnvironmentModelContainer& other) = delete;

    //! **Virtual** copy assignment operator.
    /*!
     * According to C++ Guideline 60, copy assigment operators should be non-virtual. However, we violate this here.
     * The Context stores a std::unique_ptr<EnvironmentModelContainer> which implements the environment model. This
     * may be a model based on the MoveIt! planning scene or based on the SSV library.
     * The snapshot of the Context within the MotionPlanner is updated with the global Context using the copy
     * assignment operators. That is, to update the EnvironmentModelContainer, its copy assigment operator is used.
     * This, however, would only copy the members of the base class, i.e. the EnvironmentModelContainer, not those of
     * the derived class, e.g. the SSVSceneContainer.
     * This problem is also formulated here: https://www.fluentcpp.com/2020/05/22/how-to-assign-derived-classes-in-cpp/.
     * The website also provides a solution for this problem that we implement.
     * A similar solution is given here: https://www.fluentcpp.com/2017/09/08/make-polymorphic-copy-modern-cpp/.
     * However, that one is based on the clone() method and a copy constructor. But we can not use a copy constructor in
     * our solution as the object manage robot models etc. Deleting them and reconstructing them based on another object
     * is not possible.
     *
     * @param rhs Reference to original object.
     * @return Existing object to assign to.
     */
    virtual EnvironmentModelContainer& operator=(const EnvironmentModelContainer& rhs) = default;

    //! Thread-safe collision checking for specific joint configurations.
    /*!
     * Performs a collision check for the whole PlanningScene, i.e. self collisions of the robots, collisions between
     * both robots and collisions with the environment.
     *
     * @param configs Vector containing the joint configuration for which collisions are checked.
     * @return True, if configuration is valid, i.e. not in a collision.
     */
    virtual bool isValid(const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs) const = 0;

    //! Thread-safe collision checking for a specific robot with only the environment and WITHOUT the second robot.
    /*!
     * Adapts the allowed collision information to allow collisions with the second robot. Computes the inverse
     * kinematics with the RobotModelContainer. Several attempts may be performed in order to find a valid IK solution.
     *
     * @param robot ID of the robot for which the pose should be checked.
     * @param q Vector containing the joint configuration for which collisions are checked.
     * @return True, if configuration is valid, i.e. not in a collision.
     */
    virtual bool isValid(const Robot& robot, const Eigen::Matrix<double, 7, 1>& q) const = 0;

    //! Thread-safe collision checking for specific task space poses.
    /*!
     * At first, this function tries to find a valid inverse kinematics solution for each robot individually. Second,
     * if two valid configurations have been found, the function checks whether the pair of these configurations is
     * collision-free. If not, the function does another trial. Therefore, the algorithm may be expensive.
     *
     * @param poses The two desired end effector poses.
     * @param robModel Robot model that will be used for IK computations.
     * @return True, if there exists a collision-free position-level IK solution for the given poses.
     */
    virtual bool isValid(
        const std::array<Eigen::Isometry3d, NUM_OF_ROBOTS>& poses, const RobotModelContainer& robModel) const = 0;

    //! Thread-safe collision checking for a task space pose only with the environment and WITHOUT the second robot.
    /*!
     * Calls the RobotModelContainer::computeIK(...) function with a validity checker that performs collision checks.
     *
     * @param robot ID of the robot for which the pose should be checked.
     * @param w Task space pose as homogenous transformation matrix.
     * @param robModel Robot model that will be used for IK computations.
     * @return True, if there exists a collision-free position-level IK solution for the given pose.
     */
    virtual bool isValid(const Robot& robot, const Eigen::Isometry3d& w, const RobotModelContainer& robModel) const = 0;

    //! Thread-safe adding an object to the environment model.
    /*!
     * @param object Collision object to be added.
     */
    virtual void addCollisionObject(const Object& object) = 0;

    //! Get the environment model as a ROS message.
    /*!
     * Depending on the user-selected approach for environment modeling, different types of ROS messages are returned.
     *
     * @param configs Current configurations of the real robots used to visualize their collision representation.
     * @param gripperWidth Current gripper width.
     * @return ROS message type.
     */
    virtual std::variant<moveit_msgs::PlanningScene, visualization_msgs::MarkerArray> getEnvironmentMessage(
        const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs,
        const std::array<double, NUM_OF_ROBOTS>& gripperWidth) const = 0;

    //! Get the underlying planning scene.
    /*!
     * Used by some MoveIt! interfaces (PlanningPipeline etc.) to generate plans. In case there is no underlying
     * PlanningScene representation, this function returns a nullptr and planning with MoveIt! planners is not possible.
     * Only if the user selects the PlanningSceneContainer as the environment modeling approach, this function returns
     * the PlanningScene.
     */
    virtual std::shared_ptr<const planning_scene::PlanningScene> getPlanningScene() const = 0;

    //! Disable collision checks for a given robot.
    /*!
     * For instance, for decentralized planning approaches the collisions between both robots have to be ignored. A
     * MoveIt!-based path planner directly uses the PlanningScene and NOT the implemented isValid(...) functions in this
     * class. In this case, the robot-to-robot collision checks have to be deactivated before passing the PlanningScene
     * to the MoveIt! path planner.
     *
     * This function deactivates collision checks for the given robot! It further stores the "allowed collision
     * information" so that this information can be reset later on. The "allowed collision information" may be stored
     * e.g. with a collision matrix or a broccoli::geometry::SSVSceneData::PairContainer type.
     *
     * This will **not** change the version of the container as it used to allow a collisions for a whole robot which
     * is only a temporary change e.g. within a motion planner.
     *
     * @param robot Robot ID of the robot for which the collisions should be ignored.
     */
    virtual void setAllowedCollisionInfo(const Robot& robot) const = 0;

    //! Thread-safe implementation to allow collisions between the two given segments.
    /*!
     * Allow collisions between the two given objects. This will change the version of the container as it used to e.g.
     * allow a collision between a robot segment and an environment object.
     *
     * \param [in] firstElement Name of the first environment/robot object for which a collision should be allowed.
     * \param [in] secondElement Name of the second environment/robot object for which a collision should be
     * allowed. Is set to "all" if any collision is allowed for the firstElement.
     */
    virtual void setAllowedCollisionInfo(const std::string& firstElement, const std::string& secondElement) = 0;

    //! Set the allowed collision information.
    /*!
     * See EnvironmentModelContainer::setAllowedCollisionInfo(const Robot& robot).
     *
     * This function is used to reset the "allowed collision information". E.g. after having deactivated collision
     * checks for a robot one might want to reactivate them again. Therefore, private data members within the derived
     * classes are used.
     */
    virtual void resetAllowedCollisionInfo() const = 0;
};
} // namespace M2A::DualArm
