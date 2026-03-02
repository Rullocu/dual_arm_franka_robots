/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/context/container/PlanningSceneContainer.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <ros/console.h>

//! Specialized constructor.
M2A::DualArm::PlanningSceneContainer::PlanningSceneContainer(const robot_model::RobotModelPtr& dualRobotModel)
    : m_environmentModel{ std::make_shared<planning_scene::PlanningScene>(dualRobotModel) }
{
}

//! Copy assignment operator (**not thread-safe**, as accessed by base class copy assignment operator only).
M2A::DualArm::PlanningSceneContainer& M2A::DualArm::PlanningSceneContainer::operator=(const PlanningSceneContainer& rhs)
{
    // Copy data.
    EnvironmentModelContainer::operator=(rhs);
    // ERROR: m_environmentModel = rhs.m_environmentModel; // Would result in shallow copies!
    // Deep copying the planning scene instead.
    if (m_environmentModel) {
        // Update the simplified geometries of the environment model stored in the collision_detection::World. The
        // collision_detection::World has as main component implemented the collision_detection::World::objects_
        // which is an associative container that store string as a key value and a
        // collision_detection::World::Object as a mapped value. The latter contains the shapes, shape poses  and an
        // id. Updating the world consists of walking through the container, i.e. the key values/strings and add or
        // remove the objects if they differ. The map can not be accessed directly through the public API, only the
        // key values.
        std::vector<std::string> thisWorldObjects = m_environmentModel->getWorld()->getObjectIds();
        std::vector<std::string> rhsWorldObjects = rhs.m_environmentModel->getWorld()->getObjectIds();
        // Iterate through the map of the rhs container that should update the map of this container. If there
        // is an object in the rhs container that is not part of this container, add this element.
        for (const std::string& worldObjectName : rhsWorldObjects) {
            if (!m_environmentModel->getWorld()->hasObject(worldObjectName)) {
                int numberOfShapes = rhs.m_environmentModel->getWorld()->getObject(worldObjectName)->shapes_.size();
                std::vector<shapes::ShapeConstPtr> objectShapes;
                objectShapes.reserve(numberOfShapes);
                for (int ii = 0; ii < numberOfShapes; ++ii) {
                    objectShapes.emplace_back(shapes::ShapeConstPtr(
                        rhs.m_environmentModel->getWorld()->getObject(worldObjectName)->shapes_.at(ii)->clone()));
                }
                EigenSTL::vector_Isometry3d shapePoses
                    = rhs.m_environmentModel->getWorld()->getObject(worldObjectName)->shape_poses_;
                m_environmentModel->getWorldNonConst()->addToObject(worldObjectName, objectShapes, shapePoses);
            }
        }
        // Iterate through the map of this container that should be updated by the map of the rhs container.
        // If there is an object in this container that is not part of the rhs container, delete this element.
        for (const std::string& worldObjectName : thisWorldObjects) {
            if (!rhs.m_environmentModel->getWorld()->hasObject(worldObjectName)) {
                if (!m_environmentModel->getWorldNonConst()->removeObject(worldObjectName)) {
                    ROS_ERROR(
                        "PlanningSceneContainer.cpp: Tried to remove a not existing object from the PlanningScene!");
                }
            }
        }
        // Update the collision matrix.
        m_environmentModel->getAllowedCollisionMatrixNonConst() = rhs.m_environmentModel->getAllowedCollisionMatrix();
        // Update the current robot state within the environment model. The whole RobotState is copied as e.g. the
        // attached objects are also part of it and would not be transferred if only positions were updated.
        m_environmentModel->getCurrentStateNonConst() = rhs.m_environmentModel->getCurrentState();
        // Other data members.
        m_allowedCollisionInfoStorage = rhs.m_allowedCollisionInfoStorage;
    }
    return *this;
}

//! **Virtual** and **thread-safe** copy assignment operator of the base class.
M2A::DualArm::PlanningSceneContainer& M2A::DualArm::PlanningSceneContainer::operator=(
    const EnvironmentModelContainer& rhs)
{
    // Avoid self-assignment.
    if (this == &rhs) {
        return *this;
    }
    // See https://www.fluentcpp.com/2020/05/22/how-to-assign-derived-classes-in-cpp/ for further details.
    if (const auto* planningSceneRHS = dynamic_cast<PlanningSceneContainer const*>(&rhs)) {
        // Try to lock ourselves and rhs (while avoiding deadlocks).
        while (true) {
            // Lock ourselves for writing (blocking).
            pthread_rwlock_wrlock(&m_mutex);
            if (pthread_rwlock_tryrdlock(&planningSceneRHS->m_mutex) == 0) {
                // Try to lock rhs for reading. Success -> stop spinning.
                break;
            }
            {
                // Fail ->  Unlock ourselves to allow other threads to access us and thus resolve possible
                // deadlocks.
                pthread_rwlock_unlock(&m_mutex);
            }
        }
        // Call the copy assignment operator of the derived class, i.e. of SSVSceneContainer.
        *this = *planningSceneRHS;
        // Unlock rhs object and ourselves
        pthread_rwlock_unlock(&planningSceneRHS->m_mutex);
        pthread_rwlock_unlock(&m_mutex);
    }
    return *this;
}

//! Thread-safe collision checking for specific joint configurations.
bool M2A::DualArm::PlanningSceneContainer::isValid(
    const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs) const
{
    pthread_rwlock_wrlock(&m_mutex);
    m_environmentModel->getCurrentStateNonConst().setJointGroupPositions(
        PlannerConfig::get().m_planningGroupPrefix + "_1", configs.at(0));
    m_environmentModel->getCurrentStateNonConst().setJointGroupPositions(
        PlannerConfig::get().m_planningGroupPrefix + "_2", configs.at(1));
    m_environmentModel->getCurrentStateNonConst().updateCollisionBodyTransforms();
    collision_detection::CollisionResult result;
    collision_detection::CollisionRequest request; // May be parameterized appropriately.
    m_environmentModel->checkCollision(request, result);
    if (result.collision) {
        printDebugInfoNotThreadSafe();
    }
    pthread_rwlock_unlock(&m_mutex);
    return !result.collision;
}

//! Thread-safe collision checking for a specific robot with only the environment and WITHOUT the second robot.
bool M2A::DualArm::PlanningSceneContainer::isValid(const Robot& robot, const Eigen::Matrix<double, 7, 1>& q) const
{
    pthread_rwlock_wrlock(&m_mutex);
    // Deactivate collisions of the other robot and store the current AllowedCollisionMatrix to reset it later.
    m_allowedCollisionInfoStorage = m_environmentModel->getAllowedCollisionMatrix();
    setAllowedCollisionInfoNotThreadSafe(robot == Robot::first ? Robot::second : Robot::first);
    // Set the configuration of the robot and compute the FK.
    m_environmentModel->getCurrentStateNonConst().setJointGroupPositions(
        PlannerConfig::get().m_planningGroupPrefix + "_" + toString(robot), q);
    m_environmentModel->getCurrentStateNonConst().updateCollisionBodyTransforms();
    // Perform the collision computation.
    collision_detection::CollisionResult result;
    collision_detection::CollisionRequest request; // May be parameterized appropriately.
    m_environmentModel->checkCollision(request, result);
    if (result.collision) {
        printDebugInfoNotThreadSafe();
    }
    // Reset the AllowedCollisionMatrix.
    m_environmentModel->getAllowedCollisionMatrixNonConst() = m_allowedCollisionInfoStorage;
    pthread_rwlock_unlock(&m_mutex);
    return !result.collision;
}

//! Thread-safe collision checking for specific task space poses.
bool M2A::DualArm::PlanningSceneContainer::isValid(
    const std::array<Eigen::Isometry3d, NUM_OF_ROBOTS>& poses, const RobotModelContainer& robModel) const
{
    pthread_rwlock_wrlock(&m_mutex);
    std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS> configs;
    // Search for valid IK solutions with the same amount of trials as for a single robot IK solution.
    for (size_t trial = 0; trial < PlannerConfig::get().m_maxIkAttempts; ++trial) {
        // At first, search valid IK solutions for each robot individually and thereby ignore the other robot.
        for (size_t robID = 0; robID < NUM_OF_ROBOTS; ++robID) {
            // Deactivate collisions of the other robot and store the current AllowedCollisionMatrix to reset it later.
            m_allowedCollisionInfoStorage = m_environmentModel->getAllowedCollisionMatrix();
            setAllowedCollisionInfoNotThreadSafe(
                static_cast<Robot>(robID) == Robot::first ? Robot::second : Robot::first);
            // Compute the IK with a validity checker that ensures joint limits for each robot.
            // Currently, we do not allow an initial seed here.
            std::optional<Eigen::Matrix<double, 7, 1>> ikSolution = robModel.computeIK(poses.at(robID),
                nullptr, // NOLINT
                [this, robID](robot_state::RobotState* robotState, // NOLINT
                    const moveit::core::JointModelGroup* jointGroup, // NOLINT
                    const double* jointGroupVariableValues) {
                    // The IK solution is stored in the jointGroupVariableValues array.
                    Eigen::Matrix<double, 7, 1> ikSolution(jointGroupVariableValues);
                    // Check for collisions.
                    m_environmentModel->getCurrentStateNonConst().setJointGroupPositions(
                        PlannerConfig::get().m_planningGroupPrefix + "_" + toString(static_cast<Robot>(robID)),
                        ikSolution);
                    m_environmentModel->getCurrentStateNonConst().updateCollisionBodyTransforms();
                    // Check for joint limits.
                    bool withinLimits = true;
                    for (int joint = 0; joint < 7; ++joint) {
                        if ((ikSolution[joint] < PlannerConfig::get().m_minJointAngleLimit[joint])
                            || (ikSolution[joint] > PlannerConfig::get().m_maxJointAngleLimit[joint])) {
                            withinLimits = false;
                        }
                    }
                    return withinLimits;
                });
            // Reset the allowed collision matrix.
            m_environmentModel->getAllowedCollisionMatrixNonConst() = m_allowedCollisionInfoStorage;
            // If there is no valid IK, terminate.
            if (!ikSolution.has_value()) {
                ROS_ERROR_STREAM("PlanningSceneContainer.cpp: Could not compute a position IK for robot "
                    << toString(static_cast<Robot>(robID)) << " that is within the joint limits");
                pthread_rwlock_unlock(&m_mutex);
                return false;
            }
            // Else, set the configuration and continue.
            configs.at(robID) = ikSolution.value();
        }
        // Second, if for both robots there was a valid IK, check whether the robots collide in this configuration.
        collision_detection::CollisionResult result;
        collision_detection::CollisionRequest request; // May be parameterized appropriately.
        m_environmentModel->getCurrentStateNonConst().setJointGroupPositions(
            PlannerConfig::get().m_planningGroupPrefix + "_1", configs.at(0));
        m_environmentModel->getCurrentStateNonConst().setJointGroupPositions(
            PlannerConfig::get().m_planningGroupPrefix + "_2", configs.at(1));
        m_environmentModel->getCurrentStateNonConst().updateCollisionBodyTransforms();
        m_environmentModel->checkCollision(request, result);
        if (!result.collision) {
            // If they do not collide, there is at least one valid IK solution for this pair of end effector poses.
            pthread_rwlock_unlock(&m_mutex);
            return true;
        }
        printDebugInfoNotThreadSafe();
    }
    // Within the number of trials there was not a valid IK.
    pthread_rwlock_unlock(&m_mutex);
    return false;
}

//! Thread-safe collision checking for a task space pose only with the environment and WITHOUT the second robot.
bool M2A::DualArm::PlanningSceneContainer::isValid(
    const Robot& robot, const Eigen::Isometry3d& w, const RobotModelContainer& robModel) const
{
    pthread_rwlock_wrlock(&m_mutex);
    // Deactivate collisions of the other robot and store the current AllowedCollisionMatrix to reset it later.
    m_allowedCollisionInfoStorage = m_environmentModel->getAllowedCollisionMatrix();
    setAllowedCollisionInfoNotThreadSafe(robot == Robot::first ? Robot::second : Robot::first);
    // Compute the IK with a validity checker that ensures a collision-free configuration and joint limits.
    // Currently, we do not allow an initial seed here.
    std::optional<Eigen::Matrix<double, 7, 1>> ikSolution = robModel.computeIK(w, nullptr, // NOLINT
        [this, &robot](robot_state::RobotState* robotState, const moveit::core::JointModelGroup* jointGroup, // NOLINT
            const double* jointGroupVariableValues) {
            // The IK solution is stored in the jointGroupVariableValues array.
            Eigen::Matrix<double, 7, 1> ikSolution(jointGroupVariableValues);
            // Check for collisions.
            m_environmentModel->getCurrentStateNonConst().setJointGroupPositions(
                PlannerConfig::get().m_planningGroupPrefix + "_" + toString(robot), ikSolution);
            m_environmentModel->getCurrentStateNonConst().updateCollisionBodyTransforms();
            // Perform the collision computation. This is a copy of the PlanningSceneContainer::isValid(...) for
            // the joint configurations without the mutex lock.
            collision_detection::CollisionResult result;
            collision_detection::CollisionRequest request; // May be parameterized appropriately.
            m_environmentModel->checkCollision(request, result);
            bool collisionFree = !result.collision;
            if (result.collision) {
                printDebugInfoNotThreadSafe();
            }
            // Check for joint limits.
            bool withinLimits = true;
            for (int joint = 0; joint < 7; ++joint) {
                if ((ikSolution[joint] < PlannerConfig::get().m_minJointAngleLimit[joint])
                    || (ikSolution[joint] > PlannerConfig::get().m_maxJointAngleLimit[joint])) {
                    withinLimits = false;
                }
            }
            return withinLimits && collisionFree;
        });
    // Reset the allowed collision matrix.
    m_environmentModel->getAllowedCollisionMatrixNonConst() = m_allowedCollisionInfoStorage;
    pthread_rwlock_unlock(&m_mutex);
    return ikSolution.has_value();
}

//! Thread-safe adding an object to the environment model.
void M2A::DualArm::PlanningSceneContainer::addCollisionObject(const Object& object)
{
    // Lock protected memory for write.
    pthread_rwlock_wrlock(&m_mutex);
    // Check if the object, that is about to be added, already exists.
    if (m_environmentModel->getWorldNonConst()->hasObject(object.m_name)) {
        ROS_ERROR_STREAM("PlanningSceneContainer.cpp: Object "
            << object.m_name << " already exists in the environment model. It will not be added again.");
        pthread_rwlock_unlock(&m_mutex);
        return;
    }
    // Go through all the shapes that build up the object to be added.
    for (int jj = 0; jj < object.m_shapes.size(); ++jj) {
        m_environmentModel->getWorldNonConst()->addToObject(
            object.m_name, object.m_shapes.at(jj), object.m_poses.at(jj));
    }
    // Change version.
    m_version++;
    m_lastVersionChange = m_containerTime;
    pthread_rwlock_unlock(&m_mutex);
}

//! Get the underlying planning scene.
std::shared_ptr<const planning_scene::PlanningScene> M2A::DualArm::PlanningSceneContainer::getPlanningScene() const
{
    return getProtectedData<std::shared_ptr<planning_scene::PlanningScene>>(&m_environmentModel);
}

//! Get the environment model as a ROS message.
std::variant<moveit_msgs::PlanningScene, visualization_msgs::MarkerArray>
M2A::DualArm::PlanningSceneContainer::getEnvironmentMessage(
    const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs,
    const std::array<double, NUM_OF_ROBOTS>& gripperWidth) const
{
    moveit_msgs::PlanningScene planningSceneMessage;
    pthread_rwlock_wrlock(&m_mutex);
    m_environmentModel->getPlanningSceneMsg(planningSceneMessage);
    // Use the joint states of the last robot for this planning scene (one could also specify a specific robot here).
    sensor_msgs::JointState dualJointStateMessage = getDualJointStateMessage(
        { PlannerConfig::get().m_planningGroupPrefix + "_1", PlannerConfig::get().m_planningGroupPrefix + "_2" },
        configs, gripperWidth);
    // Stamp this message with the actual time. The time is required so that the robot_state_publishers, that subscribe
    // to the JointState message, can compute the /tf.
    dualJointStateMessage.header.stamp = ros::Time::now();
    planningSceneMessage.robot_state.joint_state = dualJointStateMessage;
    planningSceneMessage.is_diff = true;
    planningSceneMessage.robot_state.is_diff = true;
    pthread_rwlock_unlock(&m_mutex);
    return planningSceneMessage;
}

//! Thread-safe setter for the allowed collision matrix.
void M2A::DualArm::PlanningSceneContainer::setAllowedCollisionInfo(
    const std::string& firstElement, const std::string& secondElement)
{
    pthread_rwlock_wrlock(&m_mutex);
    m_version++;
    m_lastVersionChange = m_containerTime;
    if (secondElement != "all") {
        m_environmentModel->getAllowedCollisionMatrixNonConst().setEntry(firstElement, secondElement, true);
    } else {
        m_environmentModel->getAllowedCollisionMatrixNonConst().setEntry(firstElement, true);
    }
    pthread_rwlock_unlock(&m_mutex);
}

//! Disable collision checks for a given robot.
void M2A::DualArm::PlanningSceneContainer::setAllowedCollisionInfo(const Robot& robot) const
{
    pthread_rwlock_wrlock(&m_mutex);
    // Store the current allowed collision matrix.
    m_allowedCollisionInfoStorage = m_environmentModel->getAllowedCollisionMatrix();
    setAllowedCollisionInfoNotThreadSafe(robot);
    pthread_rwlock_unlock(&m_mutex);
}

//! Set the allowed collision matrix.
void M2A::DualArm::PlanningSceneContainer::resetAllowedCollisionInfo() const
{
    pthread_rwlock_wrlock(&m_mutex);
    m_environmentModel->getAllowedCollisionMatrixNonConst() = m_allowedCollisionInfoStorage;
    pthread_rwlock_unlock(&m_mutex);
}

//! Disable collision checks for a given robot (not thread-safe).
void M2A::DualArm::PlanningSceneContainer::setAllowedCollisionInfoNotThreadSafe(const Robot& robot) const
{
    // Get all names of the link models and the environment elements.
    const std::vector<std::string> allLinkNames = m_environmentModel->getRobotModel()->getLinkModelNames();
    // Among all link names, get the link names for the robot and store them separately. See the following discussion:
    std::vector<std::string> robotLinkNames;
    std::copy_if(
        allLinkNames.begin(), allLinkNames.end(), std::back_inserter(robotLinkNames), [&robot](const std::string& str) {
            return str.starts_with(PlannerConfig::get().m_planningGroupPrefix + "_" + toString(robot) + "_");
        });
    // Allow collisions for this robot.
    for (const auto& rob : robotLinkNames) {
        m_environmentModel->getAllowedCollisionMatrixNonConst().setEntry(rob, true);
    }
}

//! Non-thread-safe debug print out.
void M2A::DualArm::PlanningSceneContainer::printDebugInfoNotThreadSafe() const
{
    // Uncomment one of the two lines, if corresponding debug output is desired.
    // printCollisionInfoNotThreadSafe();
    // printDistanceInfoNotThreadSafe();
}

//! Non-thread-safe collision computation with console output.
void M2A::DualArm::PlanningSceneContainer::printCollisionInfoNotThreadSafe() const
{
    collision_detection::CollisionResult collisionResult;
    collision_detection::CollisionRequest detailedRequest;
    detailedRequest.contacts = true;
    detailedRequest.distance = true;
    detailedRequest.max_contacts = 10;
    detailedRequest.max_contacts_per_pair = 1;
    collisionResult.clear();
    m_environmentModel->checkCollision(detailedRequest, collisionResult);
    printCollisionInfo(collisionResult);
}

//! Non-thread-safe distance computation with console output.
void M2A::DualArm::PlanningSceneContainer::printDistanceInfoNotThreadSafe() const
{
    // Configure result information.
    collision_detection::DistanceRequest distanceRequest;
    distanceRequest.compute_gradient = false;
    distanceRequest.enable_nearest_points = true;
    distanceRequest.enable_signed_distance = true;
    distanceRequest.distance_threshold = PlannerConfig::get().m_thresholdCollisionAvoidance;
    // Compute minimum distance for each link separately.
    distanceRequest.type = collision_detection::DistanceRequestType::SINGLE;
    distanceRequest.enableGroup(m_environmentModel->getCollisionEnvUnpadded()->getRobotModel());
    distanceRequest.acm = &(m_environmentModel->getAllowedCollisionMatrix());
    distanceRequest.enable_signed_distance = true;
    // Configure result information.
    collision_detection::DistanceResult distanceResult;
    distanceResult.clear();
    distanceResult.minimum_distance.distance = 1001.0;
    // Perform distance computation.
    m_environmentModel->getCollisionEnvUnpadded()->distanceRobot(
        distanceRequest, distanceResult, m_environmentModel->getCurrentState());
    // Print info to console.
    printDistanceInfo(distanceRequest, distanceResult);
}
