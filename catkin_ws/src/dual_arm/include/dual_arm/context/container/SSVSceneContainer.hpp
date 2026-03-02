/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "broccoli/geometry/ssv/SSVScene.hpp"
#include "broccoli/geometry/ssv/SSVSegment.hpp"
#include "dual_arm/context/container/EnvironmentModelContainer.hpp"
#include "dual_arm/context/container/RobotModelContainer.hpp"
#include "dual_arm/environment/Object.hpp"
#include "dual_arm/environment/SSVLine.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include <Eigen/Core>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace M2A::DualArm {
//! Context container for the environment model.
/*!
 * The framework supports different approaches for environment modeling, e.g. PlanningSceneContainer or
 * SSVSceneContainer. Each of the approaches has to provide the public interface defined by the
 * EnvironmentModelContainer, e.g. isValid(...) checks.
 *
 * This container is based on the SSV library within broccoli:
 *   * The whole environment is modeled as one SSV scene, the \ref m_dualSSVScene.
 *   * The SSV scene consists of several SSV segments, e.g. the modeling of a robot arm or a table in the environment.
 *   * Each SSV segment consists of several SSV element which can be either of type point, line or triangular.
 * See broccoli documentation for further information.
 */
class SSVSceneContainer final : public EnvironmentModelContainer {
public:
    //! Specialized constructor.
    /*!
     * The SSVSceneContainer gets ONE RobotModel for BOTH robots, e.g. a robot model of one "big" robot with 14 DoF.
     * This model is required to get the global link transforms which are required to place the SSV segments.
     *
     * \param [in] dualRobotModel robot_model::RobotModel for the \ref m_environmentModel.
     */
    explicit SSVSceneContainer(const robot_model::RobotModelPtr& dualRobotModel);

    //! Virtual destructor.
    ~SSVSceneContainer() override = default;

    //! Delete copy constructor.
    /*!
     * @copydetails EnvironmentModelContainer::EnvironmentModelContainer(const EnvironmentModelContainer& other).
     */
    SSVSceneContainer(const SSVSceneContainer& original) = delete;

private:
    //! Copy assignment operator (**not thread-safe**, as accessed by base class copy assignment operator only).
    /*!
     * Called by the overwritten copy assignment operator of the base class. See detailed documentation there.
     * Private, as a copy assignment always happens by accessing the copy assignment operator of the base class which
     * is overwritten.
     *
     * @param rhs Reference to original object.
     * @return Existing object to assign to.
     */
    SSVSceneContainer& operator=(const SSVSceneContainer& rhs);

public:
    //! **Virtual** and **thread-safe** copy assignment operator of the base class.
    /*!
     * @copydetails EnvironmentModelContainer::operator=(const EnvironmentModelContainer& rhs).
     *
     * Uses own mutex and mutex of the reference object to guarantee thread-safe copying of members.
     */
    SSVSceneContainer& operator=(const EnvironmentModelContainer& rhs) override;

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

    //! Get the environment model as a ROS message.
    /*!
     * @copydetails EnvironmentModelContainer::getEnvironmentMessage(const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs, const std::array<double, NUM_OF_ROBOTS>& gripperWidth) const.
     */
    std::variant<moveit_msgs::PlanningScene, visualization_msgs::MarkerArray> getEnvironmentMessage(
            const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs,
            const std::array<double, NUM_OF_ROBOTS>& gripperWidth) const override;

    //! Get the underlying planning scene.
    /*!
     * @copydetails EnvironmentModelContainer::getPlanningScene() const.
     */
    std::shared_ptr<const planning_scene::PlanningScene> getPlanningScene() const override;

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

    //! Reset the allowed collision matrix with \ref m_allowedCollisionInfoStorage.
    /*!
     * @copydetails EnvironmentModelContainer::resetAllowedCollisionInfo() const.
     */
    void resetAllowedCollisionInfo() const override;
    // clang-format on

private:
    //! Safety distance that will be added to the radius of the SSV elements.
    /*!
     * This value needs to be identical to the ones that were used when generating the meshes for the visualization of
     * the SSV elements. See generate_ply.cpp.
     */
    const double m_safetyDistance{ 0.03 };

    //! Variable containing the scene with the SSV elements for the two robots.
    /*!
     * Stores the poses of the collision elements, i.e. the SSV segments, for each link of the robot and the
     * environment. The poses are stored as positions and orientations of the SSV segments w.r.t. the global world
     * frame.
     */
    mutable broccoli::geometry::SSVScene m_dualSSVScene;

    //! Counter of SSV segment that have already been generated.
    /*!
     * Each SSV segment is associated with a unique ID! This ID is used e.g. to modify the segment's pose, to delete it
     * etc. Therefore, we use this counter that increases with each added segment. The current value of the counter is
     * used as the ID for the segment to be added.
     */
    broccoli::geometry::SSVSegment::ID m_ssvSegmentCounter{ 0 };

    //! Correlates the names of the SSV segment, e.g. "panda_1_link3", with its unique identifier used to modify it.
    /*!
     * Correlates the segment ID (see \ref m_ssvSegmentCounter) with the segment name. The std::unordered_map inherently
     * already performs hashing on the string key. Therefore, it is already optimized for performance. This is not the
     * case with the standard std::map and as we do not rely on ordering, we use the std::unordered_map.
     */
    std::unordered_map<std::string, broccoli::geometry::SSVSegment::ID> m_nameIDCorrelation;

    //! Kinematic model of the two robots based on MoveIt! used to get the link transforms.
    mutable moveit::core::RobotState m_robotModel;

    //! Data that defines the SSV modeling of a FRANKA EMIKA robot.
    /*!
     * The robot is modeled with SSV line elements only. Each SSV segment has a string identifier, e.g. "link0", and a
     * number of attached SSV line elements. The following values are the same as the values used for the FCL modeling
     * in the panda_arm.xacro and hand.xacro.
     */
    const std::unordered_map<std::string, std::vector<SSVLine>> m_ssvRobot;

    //! Storage for the allowed collision info.
    /*!
     * @copydetails EnvironmentModelContainer::resetAllowedCollisionInfo() const.
     *
     * Note that the naming is misleading. The user sometimes adapts the allowed collision information which is
     * equivalent to adapting the collision pair information. In the PlanningSceneContainer, the AllowedCollisionMatrix
     * of MoveIt! is used to keep track of the information. When using the SSVSceneContainer, we rely on the
     * implementation in broccoli that defines collision pairs.
     */
    mutable broccoli::geometry::SSVSceneData::PairContainer m_allowedCollisionInfoStorage;

    //! Perform the collision checks with the SSV scene.
    /*!
     * Perform the individual steps required by the SSV library for collision computation.
     *
     * @return True, if there is no collision in the scene.
     */
    bool isCollisionFreeNotThreadSafe() const;

    //! Adds a SSV segment to the SSV scene.
    /*!
     * Each SSV segment must be assigned with an unique identifier before adding it to the scene. This function
     * generates a identifier for the segment and adds it to the scene with this ID. Further, the ID is associated with
     * the desired name in the \ref m_nameIDCorrelation.
     *
     * @param name Name of the segment.
     * @param segment SSV segment that is added to the SSV scene.
     * @return False if a segment with the ID already exists in the scene or in the \ref m_nameIDCorrelation.
     */
    bool addSegmentToSceneNotThreadSafe(const std::string& name, broccoli::geometry::SSVSegment& segment);

    //! Update the poses of the SSV segments of the robot models within the SSV scene.
    /*!
     * @param configs Configuration of both robots in [rad].
     */
    void updateRobotSSVTransformsNotThreadSafe(
        const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs) const;

    //! Update the poses of the SSV segments of one robot model within the SSV scene.
    /*!
     * @param robot Robot for which the configuration ahs to be modified.
     * @param configs Configuration of the robot in [rad].
     */
    void updateRobotSSVTransformsNotThreadSafe(const Robot& robot, const Eigen::Matrix<double, 7, 1>& q) const;

    //! Disable collision checks for a given robot (not thread-safe).
    /*!
     * @copydetails PlanningSceneContainer::setAllowedCollisionInfo(const Robot& robot) const.
     *
     * This is non-thread-safe implementation called from within the member functions.
     */
    void setAllowedCollisionInfoNotThreadSafe(const Robot& robot) const;

    //! Disable collision checks for a given SSV segment (not thread-safe).
    /*!
     * @param segment Name of the segment for which all collision pairs should be removed.
     */
    void setAllowedCollisionInfoNotThreadSafe(const std::string& segment) const;

    //! Reset the allowed collision matrix with \ref m_allowedCollisionInfoStorage (not thread-safe).
    /*!
     * @copydetails PlanningSceneContainer::resetAllowedCollisionInfo() const.
     */
    void resetAllowedCollisionInfoNotThreadSafe() const;
};
} // namespace M2A::DualArm
