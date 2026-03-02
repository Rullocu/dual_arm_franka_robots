/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/context/container/SSVSceneContainer.hpp"
#include "broccoli/io/ply/PLYFileConverter.hpp"
#include "dual_arm/environment/GeometricShapeToSSVConverter.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <filesystem>
#include <ros/console.h>
#include <ros/package.h>

//! Specialized constructor.
M2A::DualArm::SSVSceneContainer::SSVSceneContainer(const robot_model::RobotModelPtr& dualRobotModel)
    : m_robotModel(dualRobotModel)
    // The following values are the same as the values used for the FCL modeling in the panda_arm.xacro and hand.xacro.
    , m_ssvRobot{ { "link0", { { 0.06 + m_safetyDistance, 0.03, { -0.075, 0, 0.06 }, { 0, M_PI / 2, 0 } } } },
        { "link1", { { 0.06 + m_safetyDistance, 0.283, { 0, 0, -0.1915 }, { 0.0, 0.0, 0.0 } } } },
        { "link2", { { 0.06 + m_safetyDistance, 0.12, { 0, 0, 0 }, { 0, 0, 0 } } } },
        { "link3", { { 0.06 + m_safetyDistance, 0.15, { 0, 0, -0.145 }, { 0, 0, 0 } } } },
        { "link4", { { 0.06 + m_safetyDistance, 0.12, { 0, 0, 0 }, { 0, 0, 0 } } } },
        { "link5",
            { { 0.06 + m_safetyDistance, 0.1, { 0, 0, -0.26 }, { 0, 0, 0 } },
                { 0.025 + m_safetyDistance, 0.14, { 0, 0.08, -0.13 }, { 0, 0, 0 } } } },
        { "link6", { { 0.05 + m_safetyDistance, 0.08, { 0, 0, -0.03 }, { 0, 0, 0 } } } },
        { "link7", { { 0.04 + m_safetyDistance, 0.14, { 0, 0, 0.01 }, { 0, 0, 0 } } } },
        { "link8", { { 0.03 + m_safetyDistance, 0.01, { 0.0424, 0.0424, -0.0250 }, { M_PI, M_PI / 2, M_PI / 2 } } } },
        // ToDo { "camera", { { 0.01 + m_safetyDistance, 0.18, { 0.042, -0.042, 0.05 }, { M_PI / 2, 0, -M_PI / 4 } } }
        // },
        { "hand",
            { { 0.04 + m_safetyDistance, 0.1, { 0, 0, 0.04 }, { 0, M_PI / 2, M_PI / 2 } },
                { 0.02 + m_safetyDistance, 0.1, { 0, 0, 0.1 }, { 0, M_PI / 2, M_PI / 2 } } } } }

{
    // Generate the SSV segments of the robot based on \ref m_ssvRobot.
    for (size_t robot = 0; robot < NUM_OF_ROBOTS; ++robot) {
        // Generate the SSV segment for each robot.
        for (const auto& segmentData : m_ssvRobot) {
            broccoli::geometry::SSVSegment segment{};
            // Add each line element to the segment.
            for (const auto& line : segmentData.second) {
                segment.addElement(line.generateSSV());
            }
            if (!addSegmentToSceneNotThreadSafe(PlannerConfig::get().m_planningGroupPrefix + "_"
                        + toString(static_cast<Robot>(robot)) + "_" + segmentData.first,
                    segment)) {
                ROS_ERROR_STREAM("SSVSceneContainer.cpp: " << segmentData.first << " already exists in the SSV scene!");
            }
        }
    }
    // Define the pairs for which collisions have to be computed. The logic of the PlanningScene, i.e. the alternative
    // environment modeling approach, is to have all collisions enabled by default and then there are defined pairs
    // for which a collision is allowed. These pairs are defined in the dual_panda.srdf.xacro file. Thus, we also first
    // activate all collisions and then we read out the information about allowed collision from the SRDF.
    m_dualSSVScene.setPairsAll();
    for (const auto& disabledPair : m_robotModel.getRobotModel()->getSRDF()->getDisabledCollisionPairs()) {
        // The string names in the m_ssvRobot define all existing SSV elements of the robots. So we check if they are a
        // suffix of the given link name (Is "link7" a suffix of "panda_2_link7"? --> Yes, this is a robot link that has
        // been modeled with SSV; Is "link7" a suffix of "panda_2_leftfinger"? --> No, this is not a modeled link).
        auto ssvExists = [this](const std::string& linkName) {
            return std::any_of(m_ssvRobot.begin(), m_ssvRobot.end(),
                [&linkName](const auto& ssvSegment) { return linkName.ends_with(ssvSegment.first); });
        };
        if (ssvExists(disabledPair.link1_) && ssvExists(disabledPair.link2_)) {
            if (!m_dualSSVScene.removePair(
                    m_nameIDCorrelation.at(disabledPair.link1_), m_nameIDCorrelation.at(disabledPair.link2_))) {
                ROS_WARN_STREAM("SSVSceneContainer.cpp: Tried to remove collision pair "
                    << disabledPair.link1_ << " and " << disabledPair.link2_ << ". However, it was never registered!");
            }
        }
    }
    // All greater distances will be discarded. Used for acceleration.
    m_dualSSVScene.setMaximumDistance(PlannerConfig::get().m_thresholdCollisionAvoidance);
    // Optional: Multi-threaded approach.
    m_dualSSVScene.setThreadPriorityPreProcessing(0); // Has an impact on LinuxRT or QNX Neutrino for example
    m_dualSSVScene.setThreadPriorityProcessing(0); // Has an impact on LinuxRT or QNX Neutrino for example
    m_dualSSVScene.setThreadCountPreProcessing(1); // Use only one thread (single-threaded) for pre-processing
    m_dualSSVScene.setThreadCountProcessing(2); // Use two-threads (multi-threaded) for processing
    // Uncomment to automatically determine the optimal choice of thread-counts (pre-processing and processing).
    m_dualSSVScene.autoTune(1, 4, 1, 4);
}

//! Copy assignment operator (**not thread-safe**, as accessed by base class copy assignment operator only).
M2A::DualArm::SSVSceneContainer& M2A::DualArm::SSVSceneContainer::operator=(const SSVSceneContainer& rhs)
{
    // Copy non-const data.
    EnvironmentModelContainer::operator=(rhs);
    // m_safetyDistance = rhs.m_safetyDistance; --> const data member must not be modified.
    m_dualSSVScene = rhs.m_dualSSVScene;
    m_ssvSegmentCounter = rhs.m_ssvSegmentCounter;
    m_nameIDCorrelation = rhs.m_nameIDCorrelation;
    m_robotModel = rhs.m_robotModel;
    // m_ssvRobot = rhs.m_ssvRobot; --> const data member must not be modified.
    m_allowedCollisionInfoStorage = rhs.m_allowedCollisionInfoStorage;
    return *this;
}

//! **Virtual** copy assignment operator of the base class.
M2A::DualArm::SSVSceneContainer& M2A::DualArm::SSVSceneContainer::operator=(const EnvironmentModelContainer& rhs)
{
    // Avoid self-assignment.
    if (this == &rhs) {
        return *this;
    }
    // See https://www.fluentcpp.com/2020/05/22/how-to-assign-derived-classes-in-cpp/ for further details.
    if (const auto* ssvSceneRHS = dynamic_cast<SSVSceneContainer const*>(&rhs)) {
        // Try to lock ourselves and rhs (while avoiding deadlocks).
        while (true) {
            // Lock ourselves for writing (blocking).
            pthread_rwlock_wrlock(&m_mutex);
            if (pthread_rwlock_tryrdlock(&ssvSceneRHS->m_mutex) == 0) {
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
        *this = *ssvSceneRHS;
        // Unlock rhs object and ourselves.
        pthread_rwlock_unlock(&ssvSceneRHS->m_mutex);
        pthread_rwlock_unlock(&m_mutex);
    }
    return *this;
}

//! Thread-safe collision checking for specific joint configurations.
bool M2A::DualArm::SSVSceneContainer::isValid(
    const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs) const
{
    pthread_rwlock_wrlock(&m_mutex);
    // Update the kinematic model of the two robots with the desired joint configuration
    updateRobotSSVTransformsNotThreadSafe(configs);
    // Perform collision check.
    bool collisionFree = isCollisionFreeNotThreadSafe();
    pthread_rwlock_unlock(&m_mutex);
    return collisionFree;
}

//! Thread-safe collision checking for a specific robot with only the environment and WITHOUT the second robot.
bool M2A::DualArm::SSVSceneContainer::isValid(const Robot& robot, const Eigen::Matrix<double, 7, 1>& q) const
{
    pthread_rwlock_wrlock(&m_mutex);
    // Deactivate collisions of the other robot and store the current pairs to reset them later.
    m_allowedCollisionInfoStorage = m_dualSSVScene.pairs();
    setAllowedCollisionInfoNotThreadSafe(robot == Robot::first ? Robot::second : Robot::first);
    // Update the kinematic model of the two robots with the desired joint configuration
    updateRobotSSVTransformsNotThreadSafe(robot, q);
    // Perform collision check.
    bool collisionFree = isCollisionFreeNotThreadSafe();
    // Reset the collision pairs.
    resetAllowedCollisionInfoNotThreadSafe();
    pthread_rwlock_unlock(&m_mutex);
    return collisionFree;
}

//! Thread-safe collision checking for specific task space poses.
bool M2A::DualArm::SSVSceneContainer::isValid(
    const std::array<Eigen::Isometry3d, NUM_OF_ROBOTS>& poses, const RobotModelContainer& robModel) const
{
    pthread_rwlock_wrlock(&m_mutex);
    std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS> configs;
    // Search for valid IK solutions with the same amount of trials as for a single robot IK solution.
    for (size_t trial = 0; trial < PlannerConfig::get().m_maxIkAttempts; ++trial) {
        // At first, search valid IK solutions for each robot individually and thereby ignore the other robot.
        for (size_t robID = 0; robID < NUM_OF_ROBOTS; ++robID) {
            // Deactivate collisions of the other robot and store the current pairs to reset them later.
            m_allowedCollisionInfoStorage = m_dualSSVScene.pairs();
            setAllowedCollisionInfoNotThreadSafe(
                static_cast<Robot>(robID) == Robot::first ? Robot::second : Robot::first);
            // Compute the IK with a validity checker that ensures joint limits for each robot.
            // Currently, we do not allow an initial seed here.
            std::optional<Eigen::Matrix<double, 7, 1>> ikSolution = robModel.computeIK(poses.at(robID),
                nullptr, // NOLINT
                [this, &robID](robot_state::RobotState* robotState, // NOLINT
                    const moveit::core::JointModelGroup* jointGroup, // NOLINT
                    const double* jointGroupVariableValues) {
                    // The IK solution is stored in the jointGroupVariableValues array.
                    Eigen::Matrix<double, 7, 1> ikSolution(jointGroupVariableValues);
                    // Update the transforms.
                    updateRobotSSVTransformsNotThreadSafe(static_cast<Robot>(robID), ikSolution);
                    // Perform the collision computation.
                    bool collisionFree = isCollisionFreeNotThreadSafe();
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
            // Reset the collision pairs.
            resetAllowedCollisionInfoNotThreadSafe();
            // If there is no valid IK, terminate.
            if (!ikSolution.has_value()) {
                ROS_ERROR_STREAM("SSVSceneContainer.cpp: Could not compute a position IK for "
                    << toString(static_cast<Robot>(robID)) << " that is within the joint limits");
                pthread_rwlock_unlock(&m_mutex);
                return false;
            }
            // Else, set the configuration and continue.
            configs.at(robID) = ikSolution.value();
        }
        // Second, if for both robots there was a valid IK, check whether the robots collide in this configuration.
        updateRobotSSVTransformsNotThreadSafe(configs);
        // Perform collision check.
        if (isCollisionFreeNotThreadSafe()) {
            // If they do not collide, there is at least one valid IK solution for this pair of end effector poses.
            pthread_rwlock_unlock(&m_mutex);
            return true;
        }
    }
    // Within the number of trials there was not a valid IK.
    pthread_rwlock_unlock(&m_mutex);
    return false;
}

//! Thread-safe collision checking for a task space pose only with the environment and NOT the other robot.
bool M2A::DualArm::SSVSceneContainer::isValid(
    const Robot& robot, const Eigen::Isometry3d& w, const RobotModelContainer& robModel) const
{
    pthread_rwlock_wrlock(&m_mutex);
    // Deactivate collisions of the other robot and store the current pairs to reset them later.
    m_allowedCollisionInfoStorage = m_dualSSVScene.pairs();
    setAllowedCollisionInfoNotThreadSafe(robot == Robot::first ? Robot::second : Robot::first);
    // Compute the IK with a validity checker that ensures a collision-free configuration and joint limits.
    // Currently, we do not allow an initial seed here.
    std::optional<Eigen::Matrix<double, 7, 1>> ikSolution = robModel.computeIK(w, nullptr, // NOLINT
        [this, &robot](robot_state::RobotState* robotState, const moveit::core::JointModelGroup* jointGroup, // NOLINT
            const double* jointGroupVariableValues) {
            // The IK solution is stored in the jointGroupVariableValues array.
            Eigen::Matrix<double, 7, 1> ikSolution(jointGroupVariableValues);
            // Update the transforms.
            updateRobotSSVTransformsNotThreadSafe(robot, ikSolution);
            // Perform the collision computation.
            bool collisionFree = isCollisionFreeNotThreadSafe();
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
    // Reset the collision pairs.
    resetAllowedCollisionInfoNotThreadSafe();
    pthread_rwlock_unlock(&m_mutex);
    return ikSolution.has_value();
}

//! Thread-safe adding an object to the environment model.
void M2A::DualArm::SSVSceneContainer::addCollisionObject(const Object& object)
{
    // Lock protected memory for write.
    pthread_rwlock_wrlock(&m_mutex);
    // Check if the object, that is about to be added, already exists. In this case, update the SSV elements that are
    // attached to the already existing segment. See also comments in setAllowedCollisionInfo(const std::string&
    // firstElement, const std::string& secondElement). Else generate a new SSV segment and attach it to the scene.
    if (m_nameIDCorrelation.find(object.m_name) == m_nameIDCorrelation.end()) {
        broccoli::geometry::SSVSegment emptySegment{};
        if (!addSegmentToSceneNotThreadSafe(object.m_name, emptySegment)) {
            ROS_ERROR_STREAM("SSVSceneContainer.cpp: Should not happen. Implementation Error!");
            pthread_rwlock_unlock(&m_mutex);
            return;
        }
    } else {
        ROS_WARN_STREAM("SSVSceneContainer.cpp: Object "
            << object.m_name << " already exists in the environment model. The elements of the segment are updated!");
    }
    // Add the object to the SSV segment. broccoli does not provide an interface to change a segment pairs at once.
    // There is only a getter, no setter. Thus, we have to use a const_cast here.
    auto& ssvSegment
        = const_cast<broccoli::geometry::SSVSegment&>(m_dualSSVScene.segment(m_nameIDCorrelation.at(object.m_name)));
    // The object may consist of several SSV elements. We use an ID for the STL file names that we generate for the
    // visualization.
    unsigned int ssvElementCounter = 0;
    // Lambda to generate the STL visualization files for a container with several SSV element of the same type.
    auto generateStlFile = [&object, &ssvElementCounter](const auto& ssvElements) {
        const std::string stlFilePath = ros::package::getPath("dual_arm") + "/models/environment_ssv";
        // If the STL files for this object already exist, skip.
        if (std::any_of(std::filesystem::begin(std::filesystem::directory_iterator(stlFilePath)),
                std::filesystem::end(std::filesystem::directory_iterator(stlFilePath)), [&object](const auto& element) {
                    return element.path().filename().string().starts_with(object.m_name);
                })) {
            ROS_WARN_STREAM("There are already STL files for "
                << object.m_name << "! No files will be created. Delete, if you want to recreate the STL files.");
            return;
        }
        // If the STL files do not exist yet, generate them.
        for (const auto& ssvElement : ssvElements) {
            std::string objectName = object.m_name + "_" + std::to_string(ssvElementCounter++);
            // Generate PLY file.
            broccoli::io::PLYFile plyFile;
            broccoli::io::PLYFileConverter::convert(ssvElement.createMesh(50), plyFile);
            plyFile.writeFile(
                stlFilePath + "/" + objectName + ".ply", broccoli::io::PLYFormat::Type::BINARY_LITTLE_ENDIAN);
            // Convert PLY to STL.
            std::string command = stlFilePath + "/viewertools/convert3DFile.py" + " -i " + stlFilePath + "/"
                + objectName + ".ply" + " -o " + stlFilePath + "/" + objectName + ".stl --stl-binary";
            system(command.c_str());
            // Remove PLY file.
            std::remove((stlFilePath + "/" + objectName + ".ply").c_str());
        }
    };
    // Depending on the shape types, we generate the SSV elements and, if necessary, generate the STL files.
    for (int ii = 0; ii < object.m_shapes.size(); ++ii) {
        if (const auto* box = dynamic_cast<shapes::Box const*>(object.m_shapes.at(ii).get())) {
            std::vector<broccoli::geometry::SSVTriangleElement> triangleElements
                = GeometricShapeToSSVConverter::convert(*box, object.m_poses.at(ii));
            for (auto& triangleSSV : triangleElements) {
                ssvSegment.addElement(triangleSSV);
            }
            generateStlFile(triangleElements);
        } else if (const auto* cylinder = dynamic_cast<shapes::Cylinder const*>(object.m_shapes.at(ii).get())) {
            broccoli::geometry::SSVLineElement lineSSV
                = GeometricShapeToSSVConverter::convert(*cylinder, object.m_poses.at(ii));
            ssvSegment.addElement(lineSSV);
            generateStlFile(std::vector<broccoli::geometry::SSVLineElement>(1, lineSSV));
        } else if (const auto* sphere = dynamic_cast<shapes::Sphere const*>(object.m_shapes.at(ii).get())) {
            broccoli::geometry::SSVPointElement pointSSV
                = GeometricShapeToSSVConverter::convert(*sphere, object.m_poses.at(ii));
            ssvSegment.addElement(pointSSV);
            generateStlFile(std::vector<broccoli::geometry::SSVPointElement>(1, pointSSV));
        }
    }
    // Change version.
    m_version++;
    m_lastVersionChange = m_containerTime;
    pthread_rwlock_unlock(&m_mutex);
}

//! Get the environment model as a ROS message.
std::variant<moveit_msgs::PlanningScene, visualization_msgs::MarkerArray>
M2A::DualArm::SSVSceneContainer::getEnvironmentMessage(
    const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs,
    const std::array<double, NUM_OF_ROBOTS>& /*gripperWidth*/) const
{
    visualization_msgs::MarkerArray ssvSceneMessage;
    ssvSceneMessage.markers.clear();
    // With the new environment message, we want the already existing markers to disappear.
    visualization_msgs::Marker markerD;
    markerD.header.frame_id = "world";
    markerD.action = visualization_msgs::Marker::DELETEALL;
    ssvSceneMessage.markers.emplace_back(markerD);
    pthread_rwlock_wrlock(&m_mutex);
    // Update transforms.
    updateRobotSSVTransformsNotThreadSafe(configs);
    int markerID = 0;
    // ------------------------------------------
    // Visualize the SSV segments for each robot.
    // ------------------------------------------
    for (size_t robot = 0; robot < NUM_OF_ROBOTS; ++robot) {
        for (const auto& link : m_ssvRobot) {
            if (link.first == "camera") {
                // The camera is not modeled with SSV yet. ToDo.
                continue;
            }
            // Rotate and translate SSV segments according to its pertaining robot link position
            Eigen::Affine3d linkTransf = m_robotModel.getGlobalLinkTransform(PlannerConfig::get().m_planningGroupPrefix
                + "_" + toString(static_cast<Robot>(robot)) + "_" + link.first);
            Eigen::Vector3d position = linkTransf.translation();
            Eigen::Matrix3d orientation = linkTransf.linear();
            for (size_t ssvElementCounter = 0; ssvElementCounter < link.second.size(); ++ssvElementCounter) {
                // Rotate and translate LineElement according to its pertaining robot link position and its position
                // inside its segment
                Eigen::Quaterniond qGlobalLinkTransf(orientation);
                Eigen::AngleAxisd rollAngle(link.second.at(ssvElementCounter).m_rpy[0], Eigen::Vector3d::UnitX());
                Eigen::AngleAxisd yawAngle(link.second.at(ssvElementCounter).m_rpy[2], Eigen::Vector3d::UnitZ());
                Eigen::AngleAxisd pitchAngle(link.second.at(ssvElementCounter).m_rpy[1], Eigen::Vector3d::UnitY());
                Eigen::Quaternion<double> qURDF = yawAngle * pitchAngle * rollAngle;
                Eigen::Quaterniond q = (qGlobalLinkTransf * qURDF).normalized();
                Eigen::Matrix3d qmat = qGlobalLinkTransf.toRotationMatrix();
                Eigen::Vector3d xyz = qmat * link.second.at(ssvElementCounter).m_xyz;
                // Set up the visualization message containing the geometry and position of the LineElement
                visualization_msgs::Marker marker;
                marker.header.frame_id = "world";
                marker.header.stamp = ros::Time();
                marker.ns = "robots";
                marker.id = markerID++;
                marker.type = visualization_msgs::Marker::MESH_RESOURCE;
                marker.action = visualization_msgs::Marker::ADD;
                marker.pose.position.x = position[0] + xyz[0];
                marker.pose.position.y = position[1] + xyz[1];
                marker.pose.position.z = position[2] + xyz[2];
                marker.pose.orientation.x = q.x();
                marker.pose.orientation.y = q.y();
                marker.pose.orientation.z = q.z();
                marker.pose.orientation.w = q.w();
                marker.scale.x = 1;
                marker.scale.y = 1;
                marker.scale.z = 1;
                marker.color.a = 0.5;
                marker.color.r = 0.0;
                marker.color.g = 1.0;
                marker.color.b = 0.0;
                marker.mesh_resource = "package://dual_arm/models/robot_ssv/" + link.first + "_"
                    + std::to_string(ssvElementCounter) + "_ssv.stl";
                ssvSceneMessage.markers.push_back(marker);
            }
        }
    }
    // ------------------------------------------
    // Visualize the closest points and the connection line.
    // ------------------------------------------
    // Lambda to generate the markers for connection points.
    auto generateVisualizationPoint = [&markerID](const Eigen::Vector3d& position) {
        visualization_msgs::Marker point;
        point.header.frame_id = "world";
        point.header.stamp = ros::Time();
        point.ns = "distance_points";
        point.id = markerID++;
        point.type = visualization_msgs::Marker::SPHERE;
        point.action = visualization_msgs::Marker::ADD;
        point.pose.position.x = position[0];
        point.pose.position.y = position[1];
        point.pose.position.z = position[2];
        point.pose.orientation.w = 1.0;
        point.pose.orientation.x = 0.0;
        point.pose.orientation.y = 0.0;
        point.pose.orientation.z = 0.0;
        point.scale.x = 0.01;
        point.scale.y = 0.01;
        point.scale.z = 0.01;
        point.color.a = 1.0;
        point.color.r = 1.0;
        point.color.g = 0.0;
        point.color.b = 0.0;
        return point;
    };
    //    // Perform collision checks.
    //    m_dualSSVScene.evaluate();
    //    for (const auto& dist : m_dualSSVScene.distances()) {
    //        Eigen::Vector3d firstSurfacePoint = dist.firstPoint() + dist.connection().normalized() *
    //        dist.firstRadius(); Eigen::Vector3d secondSurfacePoint = dist.secondPoint() -
    //        dist.connection().normalized() * dist.secondRadius();
    //        // Points.
    //        ssvSceneMessage.markers.push_back(generateVisualizationPoint(firstSurfacePoint));
    //        ssvSceneMessage.markers.push_back(generateVisualizationPoint(secondSurfacePoint));
    //        // Connection Line.
    //        visualization_msgs::Marker line;
    //        line.header.frame_id = "world";
    //        line.header.stamp = ros::Time();
    //        line.ns = "distance_points";
    //        line.id = markerID++;
    //        line.type = visualization_msgs::Marker::LINE_STRIP;
    //        line.action = visualization_msgs::Marker::ADD;
    //        line.pose.position.x = 0.0;
    //        line.pose.position.y = 0.0;
    //        line.pose.position.z = 0.0;
    //        line.pose.orientation.w = 1.0;
    //        line.pose.orientation.x = 0.0;
    //        line.pose.orientation.y = 0.0;
    //        line.pose.orientation.z = 0.0;
    //        line.points.resize(2);
    //        line.points.at(0).x = firstSurfacePoint[0];
    //        line.points.at(0).y = firstSurfacePoint[1];
    //        line.points.at(0).z = firstSurfacePoint[2];
    //        line.points.at(1).x = secondSurfacePoint[0];
    //        line.points.at(1).y = secondSurfacePoint[1];
    //        line.points.at(1).z = secondSurfacePoint[2];
    //        line.scale.x = 0.002;
    //        line.color.a = 1.0;
    //        line.color.r = 1.0;
    //        line.color.g = 0.0;
    //        line.color.b = 0.0;
    //        ssvSceneMessage.markers.push_back(line);
    //    }
    // ------------------------------------------
    // Visualize the SSV segments for the environment.
    // ------------------------------------------
    // Visualize all STL in the environment_ssv folder.
    for (const auto& filename :
        std::filesystem::directory_iterator(ros::package::getPath("dual_arm") + "/models/environment_ssv/")) {
        if (filename.path().filename().string().ends_with(".stl")) {
            visualization_msgs::Marker marker;
            marker.header.frame_id = "world";
            marker.header.stamp = ros::Time();
            marker.ns = "environment";
            marker.id = markerID++;
            marker.type = visualization_msgs::Marker::MESH_RESOURCE;
            marker.action = visualization_msgs::Marker::ADD;
            marker.pose.position.x = 0.0;
            marker.pose.position.y = 0.0;
            marker.pose.position.z = 0.0;
            marker.pose.orientation.x = 0.0;
            marker.pose.orientation.y = 0.0;
            marker.pose.orientation.z = 0.0;
            marker.pose.orientation.w = 1.0;
            marker.scale.x = 1;
            marker.scale.y = 1;
            marker.scale.z = 1;
            marker.color.a = 0.5;
            marker.color.r = 0.0;
            marker.color.g = 1.0;
            marker.color.b = 0.0;
            marker.mesh_resource = "package://dual_arm/models/environment_ssv/" + filename.path().filename().string();
            ssvSceneMessage.markers.push_back(marker);
        }
    }
    pthread_rwlock_unlock(&m_mutex);
    return ssvSceneMessage;
}

//! Thread-safe setter for the allowed collision matrix.
void M2A::DualArm::SSVSceneContainer::setAllowedCollisionInfo(
    const std::string& firstElement, const std::string& secondElement)
{
    pthread_rwlock_wrlock(&m_mutex);
    // It may happen that allowed collisions for an element are set that is not yet part of the SSV scene. E.g. during
    // program start up, the allowed collision information between a box and panda_1_link1 may be set, although the box
    // is not yet part of the environment.
    // Therefore, if the element does not exist yet, we add it to the scene. Note that we add an "empty" segment to the
    // scene, i.e. a segment without any SSV element and only a name and an ID. The SSV elements will be added later on
    // when the object information is passed e.g. by the addCollisionObject(const Object& object) call.
    auto addSegmentIfNotExist = [this](const std::string& segmentName) {
        if (m_nameIDCorrelation.find(segmentName) == m_nameIDCorrelation.end()) {
            broccoli::geometry::SSVSegment emptySegment{};
            if (!addSegmentToSceneNotThreadSafe(segmentName, emptySegment)) {
                ROS_ERROR_STREAM("SSVSceneContainer.cpp: " << segmentName
                                                           << " exists in the SSV scene but the ID is not within the "
                                                              "name-ID-correlation. Implementation Error!");
            }
        }
    };
    addSegmentIfNotExist(firstElement);
    // Remove the collision pair.
    if (secondElement != "all") {
        addSegmentIfNotExist(secondElement);
        if (!m_dualSSVScene.removePair(m_nameIDCorrelation.at(firstElement), m_nameIDCorrelation.at(secondElement))) {
            ROS_WARN_STREAM("SSVSceneContainer.cpp: Tried to remove the collision pair "
                << firstElement << " and " << secondElement << ". However, it was never registered!");
            // No update of the container version in this case.
            pthread_rwlock_unlock(&m_mutex);
            return;
        }
    } else {
        setAllowedCollisionInfoNotThreadSafe(firstElement);
    }
    m_version++;
    m_lastVersionChange = m_containerTime;
    pthread_rwlock_unlock(&m_mutex);
}

//! Disable robot-to-robot collision checks.
void M2A::DualArm::SSVSceneContainer::setAllowedCollisionInfo(const Robot& robot) const
{
    pthread_rwlock_wrlock(&m_mutex);
    // Store the current allowed collision pairs.
    m_allowedCollisionInfoStorage = m_dualSSVScene.pairs();
    setAllowedCollisionInfoNotThreadSafe(robot);
    pthread_rwlock_unlock(&m_mutex);
}

//! Set the allowed collision matrix.
void M2A::DualArm::SSVSceneContainer::resetAllowedCollisionInfo() const
{
    pthread_rwlock_wrlock(&m_mutex);
    resetAllowedCollisionInfoNotThreadSafe();
    pthread_rwlock_unlock(&m_mutex);
}

//! Get the underlying planning scene.
std::shared_ptr<const planning_scene::PlanningScene> M2A::DualArm::SSVSceneContainer::getPlanningScene() const
{
    // In contrast to the PlanningSceneContainer, the SSVSceneContainer is not based on MoveIt! PlanningScenes.
    return nullptr;
}

//! Perform the collision checks with the SSV scene.
bool M2A::DualArm::SSVSceneContainer::isCollisionFreeNotThreadSafe() const
{
    bool collisionFree{ true };
    if (!m_dualSSVScene.evaluate()) {
        ROS_ERROR("SSVSceneContainer.cpp: SSVScene::evaluate() call was unsuccessful!");
        collisionFree = false;
    }
    if (m_dualSSVScene.distances().empty()) {
        ROS_WARN("SSVSceneContainer.cpp: SSVScene::evaluate() did not compute any distance!");
        collisionFree = false;
    }
    if (m_dualSSVScene.minimumDistance().distance() < 0.0) {
        // Debugging.
        //        for (const auto& el : m_dualSSVScene.distances()) {
        //            ROS_WARN_STREAM("SSVSceneContainer.cpp: The distance between "
        //                << m_dualSSVScene.segment(el.firstID()).name() << " and "
        //                << m_dualSSVScene.segment(el.secondID()).name() << " is " << std::to_string(el.distance()));
        //        }
        collisionFree = false;
    }
    return collisionFree;
}

//! Adds a SSV segment to the SSV scene.
bool M2A::DualArm::SSVSceneContainer::addSegmentToSceneNotThreadSafe(
    const std::string& name, broccoli::geometry::SSVSegment& segment)
{
    broccoli::geometry::SSVSegment::ID newID = m_ssvSegmentCounter;
    m_ssvSegmentCounter++;
    segment.setName(name);
    segment.setID(newID);
    // Note that we also want to add empty segments to the scene which are updated later on. However, broccoli does not
    // support to add empty segments. Therefore, we add a dummy point element in case the segment is empty.
    if (segment.localPointElements().empty() && segment.localLineElements().empty()
        && segment.localTriangleElements().empty()) {
        ROS_WARN_STREAM(
            "SSVSceneContainer.cpp: Adding the empty SSV segment " << name << " to the scene. Adding sphere!");
        segment.addElement(broccoli::geometry::SSVPointElement(Eigen::Vector3d::Zero(), 1.0));
    }
    if (!m_dualSSVScene.addSegment(segment)) {
        return false;
    }
    if (!m_nameIDCorrelation.insert({ name, newID }).second) {
        m_dualSSVScene.removeSegment(newID);
        return false;
    }
    return true;
}

//! Update the poses of the SSV segments of the robot models within the SSV scene.
void M2A::DualArm::SSVSceneContainer::updateRobotSSVTransformsNotThreadSafe(
    const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs) const
{
    // Update the kinematic model of the two robots with the desired joint configuration
    m_robotModel.setJointGroupPositions(PlannerConfig::get().m_planningGroupPrefix + "_1", configs.at(0));
    m_robotModel.setJointGroupPositions(PlannerConfig::get().m_planningGroupPrefix + "_2", configs.at(1));
    m_robotModel.update();
    for (const auto& linkName : m_robotModel.getRobotModel()->getLinkModelNames()) {
        if (m_nameIDCorrelation.find(linkName) == m_nameIDCorrelation.end()) {
            // If there is no SSV model of the given link, skip it.
            continue;
        }
        Eigen::Affine3d linkPose = m_robotModel.getGlobalLinkTransform(linkName);
        m_dualSSVScene.setSegmentPosition(m_nameIDCorrelation.at(linkName), linkPose.translation());
        m_dualSSVScene.setSegmentOrientation(m_nameIDCorrelation.at(linkName), linkPose.linear());
    }
}

//! Update the poses of the SSV segments of one robot model within the SSV scene.
void M2A::DualArm::SSVSceneContainer::updateRobotSSVTransformsNotThreadSafe(
    const Robot& robot, const Eigen::Matrix<double, 7, 1>& q) const
{
    // Update the kinematic model of the two robots with the desired joint configuration
    m_robotModel.setJointGroupPositions(PlannerConfig::get().m_planningGroupPrefix + "_" + toString(robot), q);
    m_robotModel.update();
    // Within the dual_panda.srdf.xacro file the planning groups, i.e. JointModelGroups, are defined. Their names
    // are:
    //   * PlannerConfig::get().m_planningGroupPrefix + "_1"/"_2" for the single robots, e.g. "panda_1".
    //   * PlannerConfig::get().m_planningGroupPrefix + "_12" for the dual robot, e.g. "panda_12".
    //   * "hand_1"/"hand_2" for the two hands.
    for (const auto& linkName : m_robotModel.getRobotModel()->getLinkModelNames()) {
        if (m_nameIDCorrelation.find(linkName) == m_nameIDCorrelation.end()) {
            continue;
        }
        Eigen::Affine3d linkPose = m_robotModel.getGlobalLinkTransform(linkName);
        m_dualSSVScene.setSegmentPosition(m_nameIDCorrelation.at(linkName), linkPose.translation());
        m_dualSSVScene.setSegmentOrientation(m_nameIDCorrelation.at(linkName), linkPose.linear());
    }
}

//! Disable collision checks for a given robot (not thread-safe).
void M2A::DualArm::SSVSceneContainer::setAllowedCollisionInfoNotThreadSafe(const Robot& robot) const
{
    // Get all names of the link models and the environment elements.
    const std::vector<std::string> allLinkNames = m_robotModel.getRobotModel()->getLinkModelNames();
    // Among all link names, get the link names for the robot and store them separately. See the following
    // discussion:
    std::vector<std::string> robotLinkNames;
    std::copy_if(
        allLinkNames.begin(), allLinkNames.end(), std::back_inserter(robotLinkNames), [&robot](const std::string& str) {
            return str.starts_with(PlannerConfig::get().m_planningGroupPrefix + "_" + toString(robot) + "_");
        });
    // Allow collisions for this robot.
    for (const auto& link : robotLinkNames) {
        setAllowedCollisionInfoNotThreadSafe(link);
    }
}

//! Disable collision checks for a given SSV segment (not thread-safe).
void M2A::DualArm::SSVSceneContainer::setAllowedCollisionInfoNotThreadSafe(const std::string& segment) const
{
    // If this robot link has an associated SSV segment, deactivate the collision checks.
    const auto ssvSegmentID = m_nameIDCorrelation.find(segment);
    if (ssvSegmentID == m_nameIDCorrelation.end()) {
        return;
    }
    // Remove all collision pairs out of which one has the given name.
    // Copy the pairs that have to be deleted. Note that we first have to store the pairs within one loop and
    // then do another loop to delete the elements. Range-based for loops etc. are intended to loop over a
    // container without changing the container, else there is undefined behavior. Further, we do not want to
    // directly delete/erase elements of m_dualSSVScene.pairs(). We want to call the appropriate interface
    // function m_dualSSVScene.removePair(...).
    // Copy the pairs to delete.
    broccoli::geometry::SSVSceneData::PairContainer pairsToDelete{};
    std::copy_if(m_dualSSVScene.pairs().begin(), m_dualSSVScene.pairs().end(),
        std::inserter(pairsToDelete, pairsToDelete.begin()), [this, &ssvSegmentID](const auto& collPair) {
            return ((collPair.first == ssvSegmentID->second) || (collPair.second == ssvSegmentID->second));
        });
    // Delete the pairs.
    for (const auto& el : pairsToDelete) {
        if (!m_dualSSVScene.removePair(el.first, el.second)) {
            ROS_WARN_STREAM("SSVSceneContainer.cpp: Tried to remove collision pair "
                << m_dualSSVScene.segment(el.first).name() << " and " << m_dualSSVScene.segment(el.second).name()
                << ". However, it was never registered!");
        }
    }
}

//! Disable collision checks for a given SSV segment (not thread-safe).
void M2A::DualArm::SSVSceneContainer::resetAllowedCollisionInfoNotThreadSafe() const
{
    // broccoli does not provide an interface to change all collision pairs at once. There is only a getter, no
    // setter. Thus, we have to use a const_cast here.
    const_cast<broccoli::geometry::SSVSceneData::PairContainer&>(m_dualSSVScene.pairs())
        = m_allowedCollisionInfoStorage;
    // We use const_cast to reset the distance pairs that have to be evaluated. However, broccoli internally tracks a
    // m_pairsToEvaluateValid variable in the SSVSceneData that is set to false whenever segments change. By using
    // const_cast, we bypass this internal setting of m_pairsToEvaluateValid to false. Thus, within the next distance
    // check our reset of the pairs would not be considered. Therefore, we use the public API setMaximumDistance(...)
    // that also triggers this setting of m_pairsToEvaluateValid to false.
    double maxDistTmp = m_dualSSVScene.maximumDistance();
    m_dualSSVScene.setMaximumDistance(-maxDistTmp);
    m_dualSSVScene.setMaximumDistance(maxDistTmp);
}
