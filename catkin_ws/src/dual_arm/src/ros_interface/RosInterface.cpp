/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/ros_interface/RosInterface.hpp"
#include "dual_arm/robot/RealRobot.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/PlanningScene.h>
#include <variant>
#include <visualization_msgs/MarkerArray.h>

//! Specialized constructor.
M2A::DualArm::RosInterface::RosInterface(
    ros::NodeHandle& nh, RobotInterface& robotInterface, franka_hw::ModelBase&& robotModel)
    : m_coordMoveJSServer{ nh.advertiseService(
        "/dual_arm/coordMoveJS", &RosInterface::coordMoveJSServiceCallback, this) }
    , m_coordMoveTSServer{ nh.advertiseService(
          "/dual_arm/coordMoveTS", &RosInterface::coordMoveTSServiceCallback, this) }
    , m_jointStatePublishers{ nh.advertise<sensor_msgs::JointState>(
                                  "/dual_arm/" + PlannerConfig::get().m_planningGroupPrefix + "_1/joint_states", 1000),
        nh.advertise<sensor_msgs::JointState>(
            "/dual_arm/" + PlannerConfig::get().m_planningGroupPrefix + "_2/joint_states", 1000) }
    , m_robotInterface{ robotInterface }
    , m_planningScenePublisher{ nh.advertise<moveit_msgs::PlanningScene>("/dual_arm/dual_arm_planning_scene", 1000) }
    , m_ssvScenePublisher{ nh.advertise<visualization_msgs::MarkerArray>("/dual_arm/dual_arm_ssv_scene", 1000) }
    , m_addEnvironmentServer{ nh.advertiseService(
          "/dual_arm/addEnvironment", &RosInterface::addEnvironmentCallback, this) }
    , m_graspServer{ nh.advertiseService("/dual_arm/grasp", &RosInterface::graspServiceCallback, this) }
    , m_publisherTimer{ nh.createTimer(ros::Duration(0.05), &RosInterface::publisherTimerCallback, this) }
{
    // Initialize the robot models for the planning context. Note that the RobotModelLoader is loaded in the ROS
    // namespace of the process that the RosInterface was initialized in, e.g. in simulation "/dual_arm/gazebo/" or
    // on the real robot "/dual_arm".
    m_robotModelLoaders = []() {
        std::vector<robot_model_loader::RobotModelLoader> robotModelLoaders;
        for (int kk = 0; kk < NUM_OF_ROBOTS; ++kk) {
            // Robot models for the motion planners and for the main thread (RobotModelContainer and
            // EnvironmentModelContainer).
            for (int ii = 0; ii < NUM_OF_PLANNERS + 1; ++ii) {
                robotModelLoaders.emplace_back(
                    robot_model_loader::RobotModelLoader("/dual_arm/single_robot_description"));
                robotModelLoaders.emplace_back(
                    robot_model_loader::RobotModelLoader("/dual_arm/dual_robot_description"));
                robotModelLoaders.emplace_back(
                    robot_model_loader::RobotModelLoader("/dual_arm/dual_robot_description"));
            }
        }
        return std::move(robotModelLoaders);
    }();
    m_robotModels = [&robotModelLoaders = m_robotModelLoaders]() {
        std::vector<robot_model::RobotModelPtr> robotModels;
        robotModels.reserve(robotModelLoaders.size());
        for (const auto& element : robotModelLoaders) {
            robotModels.emplace_back(element.getModel());
        }
        return std::move(robotModels);
    }();
    // Set up the MotionFramework.
    m_motionFramework = std::make_unique<MotionFramework>(std::move(robotModel),
        std::vector<std::shared_ptr<moveit::core::RobotModel>>{ m_robotModels.begin(), m_robotModels.end() });
}

//! Callback function of the \ref m_coordMoveJSServer.
bool M2A::DualArm::RosInterface::coordMoveJSServiceCallback(
    dual_arm::CoordMoveJS::Request& req, dual_arm::CoordMoveJS::Response& res)
{
    ROS_INFO("RosInterface.cpp: Received a CoordMoveJS call.");
    // Generate the Task based on the provided waypoints.
    std::array<std::vector<Eigen::Matrix<double, 7, 1>>, NUM_OF_ROBOTS> coordTask;
    coordTask.at(0).reserve(req.waypoints1.size());
    for (const auto& waypoint : req.waypoints1) {
        coordTask.at(0).emplace_back(stdVector2Eigen(waypoint.position));
    }
    coordTask.at(1).reserve(req.waypoints2.size());
    for (const auto& waypoint : req.waypoints2) {
        coordTask.at(1).emplace_back(stdVector2Eigen(waypoint.position));
    }
    // Plan the motion.
    std::optional<int> plannerIndex = m_motionFramework->plan(coordTask);
    if (plannerIndex.has_value()) {
        ROS_INFO_STREAM("RosInterface.cpp: The following planner was fastest: " << plannerIndex.value());
    } else {
        ROS_ERROR("RosInterface.cpp: None of the motion planners found a solution.");
        res.success = false;
        return true;
    }
    // Execute the motion.
    res.success = m_robotInterface.move(*m_motionFramework, plannerIndex.value());
    return true;
}

//! Callback function of the \ref m_coordMoveTSServer.
bool M2A::DualArm::RosInterface::coordMoveTSServiceCallback(
    dual_arm::CoordMoveTS::Request& req, dual_arm::CoordMoveTS::Response& res)
{
    ROS_INFO("RosInterface.cpp: Received a CoordMoveTS call.");
    // Generate the Task based on the provided waypoints.
    std::array<std::vector<Eigen::Isometry3d>, NUM_OF_ROBOTS> coordTask;
    coordTask.at(0).reserve(req.waypoints1.size());
    for (const auto& waypoint : req.waypoints1) {
        Eigen::Vector3d desTcpPos({ waypoint.position.x, waypoint.position.y, waypoint.position.z });
        Eigen::Quaterniond desTcpOrient(
            { waypoint.orientation.w, waypoint.orientation.x, waypoint.orientation.y, waypoint.orientation.z });
        auto desFlangePoseInWorld = tcpToFlangeTransform(posRot2mat(desTcpPos, desTcpOrient));
        auto desFlangePoseInBase = worldToBaseTransform(Robot::first, desFlangePoseInWorld);
        coordTask.at(0).emplace_back(desFlangePoseInBase);
    }
    coordTask.at(1).reserve(req.waypoints2.size());
    for (const auto& waypoint : req.waypoints2) {
        Eigen::Vector3d desTcpPos({ waypoint.position.x, waypoint.position.y, waypoint.position.z });
        Eigen::Quaterniond desTcpOrient(
            { waypoint.orientation.w, waypoint.orientation.x, waypoint.orientation.y, waypoint.orientation.z });
        auto desFlangePoseInWorld = tcpToFlangeTransform(posRot2mat(desTcpPos, desTcpOrient));
        auto desFlangePoseInBase = worldToBaseTransform(Robot::second, desFlangePoseInWorld);
        coordTask.at(1).emplace_back(desFlangePoseInBase);
    }
    // We might favor joint space planning although the goal is provided in task space. The motions in joint space
    // are less error prone. For instance velocity-controlled task space motions tend to result in configurations with
    // low manipulability (including this as a secondary objective in ASC could resolved it, however).
    // We only want to use task space planning for small distance motions, e.g. for when picking up an object.
    bool favorJSPlanning = true;
    for (size_t robID = 0; robID < NUM_OF_ROBOTS; ++robID) {
        // If there is no goal for this robot or more than one, then task space planning is favored.
        if (coordTask.at(robID).size() != 1) {
            continue;
        }
        // If the distance is bigger than the threshold, joint space planning is favored.
        if ((m_motionFramework->getContextManager().getContext().getRobotDataContainer().getWTrans(
                 static_cast<Robot>(robID))
                - coordTask.at(robID).back().translation())
                .norm()
            < PlannerConfig::get().m_thresholdTaskSpacePlanning) {
            favorJSPlanning = false;
        }
    }
    // Planning result.
    std::optional<int> plannerIndex = {};
    // Do task space planning if one distance is small.
    bool taskSpacePlanningFailed = false;
    if (!favorJSPlanning) {
        // Plan in task space.
        plannerIndex = m_motionFramework->plan(coordTask);
        if (!plannerIndex.has_value()) {
            ROS_WARN("RosInterface.cpp: Task space planning failed. Trying joint space planning instead!");
            taskSpacePlanningFailed = true;
        }
    } else {
        ROS_WARN("RosInterface.cpp: Both task space goals are at high distance. Joint space planning is used!");
    }
    // Do joint space planning if both distance are high or if task space planning failed
    if (favorJSPlanning || taskSpacePlanningFailed) {
        // Plan in joint space with position-based IK.
        std::array<std::vector<Eigen::Matrix<double, 7, 1>>, NUM_OF_ROBOTS> desiredJointSpaceWaypoints;
        for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
            desiredJointSpaceWaypoints.at(ii).reserve(coordTask.at(ii).size());
            for (const auto& waypoint : coordTask.at(ii)) {
                // Use the home configuration as the initial seed but bend the first joint towards the goal.
                Eigen::Matrix<double, 7, 1> seed = PlannerConfig::get().m_home.at(static_cast<Robot>(ii));
                // Adjust the seed to face goal position
                seed[0] = std::atan2(waypoint.translation().y(), waypoint.translation().x());
                // The position-based inverse kinematics sometimes finds configurations very close to the joint limits.
                // However, for these configurations as spline interpolation often leads to overshoots and thus
                // non-feasible trajectories. Thus, we limit the feasible region in configuration space in which a goal
                // configuration is considered valid.
                const double limitFactor = 1.0;
                // Compute the IK with the defined seed and with a validity checker that ensures a collision-free
                // configuration and joint limits.
                std::optional<Eigen::Matrix<double, 7, 1>> ikSolution
                    = m_motionFramework->getContextManager().getContext().getRobotModelContainer().computeIK(waypoint,
                        &seed, // NOLINT
                        [&](robot_state::RobotState* robotState, // NOLINT
                            const moveit::core::JointModelGroup* jointGroup, // NOLINT
                            const double* jointGroupVariableValues) {
                            // The IK solution is stored in the jointGroupVariableValues array.
                            Eigen::Matrix<double, 7, 1> ikSolution(jointGroupVariableValues);
                            // Check for collisions only for this robot, NO DUAL ARM CHECK!
                            bool collisionFree = m_motionFramework->getContextManager()
                                                     .getContext()
                                                     .getEnvironmentModelContainer()
                                                     .isValid(static_cast<Robot>(ii), ikSolution);
                            // Check for joint limits.
                            bool withinLimits = true;
                            for (int joint = 0; joint < 7; ++joint) {
                                if ((ikSolution[joint] < limitFactor * PlannerConfig::get().m_minJointAngleLimit[joint])
                                    || (ikSolution[joint]
                                        > limitFactor * PlannerConfig::get().m_maxJointAngleLimit[joint])) {
                                    withinLimits = false;
                                }
                            }
                            return withinLimits && collisionFree;
                        });
                if (ikSolution.has_value()) {
                    desiredJointSpaceWaypoints.at(ii).emplace_back(ikSolution.value());
                } else {
                    ROS_ERROR("RosInterface.cpp: Position-based IK computation on goal failed!");
                    res.success = false;
                    return true;
                }
            }
        }
        plannerIndex = m_motionFramework->plan(desiredJointSpaceWaypoints);
        if (!plannerIndex.has_value()) {
            ROS_ERROR("RosInterface.cpp: None of the motion planners found a solution.");
            res.success = false;
            return true;
        }
    }
    ROS_INFO_STREAM("RosInterface.cpp: The following planner was fastest: " << plannerIndex.value());
    // Execute the motion.
    res.success = m_robotInterface.move(*m_motionFramework, plannerIndex.value());
    return true;
}

//! Callback function of the \ref m_addEnvironmentServer.
bool M2A::DualArm::RosInterface::addEnvironmentCallback(
    dual_arm::AddEnvironment::Request& req, dual_arm::AddEnvironment::Response& /*res*/)
{
    // Read the individual environment objects from the yaml file.
    auto environmentObjects = getEnvironmentFromYaml(
        posRot2mat(Eigen::Vector3d{ req.pose.position.x, req.pose.position.y, req.pose.position.z },
            Eigen::Quaterniond{
                req.pose.orientation.w, req.pose.orientation.x, req.pose.orientation.y, req.pose.orientation.z }),
        req.name.data);
    // Add all collision objects to both the context and the visualization.
    for (const auto& object : environmentObjects) {
        m_motionFramework->setContextManager().addCollisionObject(object);
    }
    return true;
}

//! Callback function of the \ref m_graspServer.
bool M2A::DualArm::RosInterface::graspServiceCallback(dual_arm::Grasp::Request& req, dual_arm::Grasp::Response& res)
{
    ROS_INFO("RosInterface.cpp: Received a Grasp call.");
    // Generate the Task based on the provided waypoints.
    std::array<std::optional<double>, NUM_OF_ROBOTS> graspingWidths = { std::nullopt, std::nullopt };
    if (req.width1.size() == 1) {
        graspingWidths.at(0) = { req.width1.front() };
    }
    if (req.width2.size() == 1) {
        graspingWidths.at(1) = { req.width2.front() };
    }
    res.success = req.open_gripper
        ? m_robotInterface.openGripper(m_motionFramework->setContextManager(), graspingWidths)
        : m_robotInterface.grasp(m_motionFramework->setContextManager(), graspingWidths, req.epsilon);
    return true;
}

//! Callback function for the \ref m_publisherTimer.
void M2A::DualArm::RosInterface::publisherTimerCallback(const ros::TimerEvent& /*timerEvent*/) const
{
    // Joint states.
    sensor_msgs::JointState jointStates;
    for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
        jointStates = getSingleJointStateMessage(
            PlannerConfig::get().m_planningGroupPrefix + "_" + toString(static_cast<Robot>(ii)),
            m_motionFramework->getContextManager().getContext().getRobotDataContainer().getQ(static_cast<Robot>(ii)),
            m_motionFramework->getContextManager().getContext().getGripperDataContainer().m_gripperWidth.at(
                static_cast<Robot>(ii)));
        m_jointStatePublishers.at(ii).publish(jointStates);
    }
    // Environment.
    std::variant<moveit_msgs::PlanningScene, visualization_msgs::MarkerArray> envMsg
        = m_motionFramework->getContextManager().getContext().getEnvironmentModelContainer().getEnvironmentMessage(
            { m_motionFramework->getContextManager().getContext().getRobotDataContainer().getQ(Robot::first),
                m_motionFramework->getContextManager().getContext().getRobotDataContainer().getQ(Robot::second) },
            { m_motionFramework->getContextManager().getContext().getGripperDataContainer().m_gripperWidth.at(0),
                m_motionFramework->getContextManager().getContext().getGripperDataContainer().m_gripperWidth.at(1) });
    if (const auto& msg = std::get_if<moveit_msgs::PlanningScene>(&envMsg)) {
        m_planningScenePublisher.publish(*msg);
    }
    if (const auto& msg = std::get_if<visualization_msgs::MarkerArray>(&envMsg)) {
        m_ssvScenePublisher.publish(*msg);
    }
}

//! Read out environment objects of a defined environment in a YAML file.
std::vector<M2A::DualArm::Object> M2A::DualArm::RosInterface::getEnvironmentFromYaml(
    const Eigen::Isometry3d& envInRobotBase, const std::string& name)
{
    // Load all objects defining the element from ROS parameter server.
    XmlRpc::XmlRpcValue objectList;
    ros::param::get("/dual_arm/" + name, objectList);
    std::vector<Object> objects{ 0 };
    // -------------------------------
    // Objects.
    // -------------------------------
    for (int ii = 0; ii < objectList.size(); ++ii) { // NOLINT
        Object object;
        XmlRpc::XmlRpcValue objectInfo = objectList[ii]; // NOLINT
        object.m_name = std::string(objectInfo["id"]);
        // -------------------------------
        // Shapes.
        // -------------------------------
        object.m_shapes.clear();
        object.m_poses.clear();
        XmlRpc::XmlRpcValue shapeList = objectInfo["shapes"];
        for (int jj = 0; jj < shapeList.size(); ++jj) { // NOLINT
            XmlRpc::XmlRpcValue shapeInfo = shapeList[jj]; // NOLINT
            // Shape type and dimension.
            auto dimension = shapeInfo["dimension"];
            switch (static_cast<int>(shapeInfo["type"])) {
            case 1:
                // Sphere with Radius.
                object.m_shapes.emplace_back(new shapes::Sphere(static_cast<double>(dimension[0])));
                break;
            case 2:
                // Attention: In the yaml file we defined the dimensions to [length, radius] which is also the order for
                // shape_msgs/SolidPrimitive.msg in ROS. However, for the constructions of an shapes::Cylinder type, the
                // order is different --> [radius, length].
                object.m_shapes.emplace_back(
                    new shapes::Cylinder(static_cast<double>(dimension[1]), static_cast<double>(dimension[0])));
                break;
            case 3:
                // Box with x,y,z.
                object.m_shapes.emplace_back(new shapes::Box(static_cast<double>(dimension[0]),
                    static_cast<double>(dimension[1]), static_cast<double>(dimension[2])));
                break;
            default:
                ROS_ERROR("RosInterfaceImplementation.cpp: Undefined primitive shape type.");
            }
            // Shape pose.
            auto position = shapeInfo["position"];
            auto orientation = shapeInfo["orientation"];
            Eigen::Isometry3d shapeInEnv
                = posRot2mat(Eigen::Vector3d{ static_cast<double>(position[0]), static_cast<double>(position[1]),
                                 static_cast<double>(position[2]) },
                    Eigen::Quaterniond{ static_cast<double>(orientation[0]), static_cast<double>(orientation[1]),
                        static_cast<double>(orientation[2]), static_cast<double>(orientation[3]) });
            // Update the pose of the static object with the dynamic pose input.
            object.m_poses.emplace_back(envInRobotBase * shapeInEnv);
        }
        objects.push_back(object);
    }
    return objects;
}
