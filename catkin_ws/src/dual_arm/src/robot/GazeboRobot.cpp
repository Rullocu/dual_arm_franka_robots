/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/robot/GazeboRobot.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <ros/console.h>

//! Called when a Plugin is first created, and after the World has been loaded. The function should not be blocking.
void gazebo::GazeboRobot::Load(physics::WorldPtr world, sdf::ElementPtr /*sdf*/)
{
    ROS_INFO("GazeboRobot.cpp: Loading the GazeboRobot world plugin.");
    m_world = world;
    // Passes the plugin's onUpdate() method as a callback function to the Gazebo Simulator's Events class instance,
    // allowing Gazebo to call the onUpdate() method at every simulation time step.
    this->m_updateConnection
        = event::Events::ConnectWorldUpdateBegin(std::bind(&GazeboRobot::onUpdate, this)); // NOLINT
    m_nh = std::make_unique<ros::NodeHandle>(ros::this_node::getNamespace());
}

//! Executes a motion using a defined motion controller.
bool gazebo::GazeboRobot::move(const M2A::DualArm::MotionFramework& /*motionFramework*/, unsigned int plannerIndex)
{
    m_plannerIndex = plannerIndex;
    // Activate the robots and reset the finished flag.
    for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
        m_robots.at(ii)->SetEnabled(true);
        m_motionFinished.at(ii) = false;
    }
    while (std::any_of(m_motionFinished.begin(), m_motionFinished.end(), [](bool finished) { return !finished; })) {
        // Wait until both trajectories are finished.
    }
    // Deactivate the robots and set the finished flag.
    for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
        m_robots.at(ii)->SetEnabled(false);
        m_motionFinished.at(ii) = true;
    }
    return true;
}

//! Grasps objects with the grippers.
bool gazebo::GazeboRobot::grasp(M2A::DualArm::ContextManager& contextManager,
    const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths, double /*epsilon*/)
{
    // Note that currently, not sophisticated grasping is implemented in simulation, i.e. only the grippers are opened.
    return openGripper(contextManager, widths);
}

//! Opens the grippers to a given width.
bool gazebo::GazeboRobot::openGripper(
    M2A::DualArm::ContextManager& /*contextManager*/, const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths)
{
    std::array<double, NUM_OF_ROBOTS> currentGripperWidth
        = { m_dualArmRosInterface->m_motionFramework->getContextManager()
                  .getContext()
                  .getGripperDataContainer()
                  .m_gripperWidth.at(0),
              m_dualArmRosInterface->m_motionFramework->getContextManager()
                  .getContext()
                  .getGripperDataContainer()
                  .m_gripperWidth.at(1) };
    for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
        if (widths.at(ii).has_value()) {
            currentGripperWidth.at(ii) = widths.at(ii).value();
        }
    }
    m_dualArmRosInterface->m_motionFramework->setContextManager().setGripperState(currentGripperWidth);
    return true;
}

//! Update method that gets called at every Gazebo simulation time step.
void gazebo::GazeboRobot::onUpdate()
{
    // Lazy initialization.
    if (!m_initialized) {
        initialize();
    }
    // Simulate robot motion.
    for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
        // The robots are either controlled by evaluating the corresponding trajectories. Or they are disabled in
        // simulation. Otherwise, they would fall due to gravity. Of course, one could also implement a gravity
        // compensation controller for this case. However, in reality, the robot is also kept at its current
        // configuration by FRANKA instead of a custom gravity compensation controller.
        if (!m_motionFinished.at(ii)) {
            control(static_cast<M2A::DualArm::Robot>(ii));
        }
    }
}

//! Simulate the robot motion.
void gazebo::GazeboRobot::control(const M2A::DualArm::Robot& robot)
{
    // Generate the current robot state that serves as an input for the controller.
    std::vector<boost::shared_ptr<physics::Joint>> joints = m_robots.at(robot)->GetJoints();
    Eigen::Matrix<double, 7, 1> q;
    Eigen::Matrix<double, 7, 1> qDot;
    for (size_t ii = 0; ii < 7; ++ii) {
        q[ii] = joints.at(ii + 1)->Position();
        qDot[ii] = joints.at(ii + 1)->GetVelocity(0);
    }
    m_robotStates.at(robot)->setJointGroupPositions(M2A::DualArm::PlannerConfig::get().m_planningGroupPrefix, q);
    m_robotStates.at(robot)->setJointGroupVelocities(M2A::DualArm::PlannerConfig::get().m_planningGroupPrefix, qDot);
    m_robotStates.at(robot)->update();
    // Evaluate the motion control function.
    Eigen::Matrix<double, 7, 1> qDotDes;
    std::tie(qDotDes, m_motionFinished.at(robot))
        = (m_dualArmRosInterface->m_motionFramework->getMotionController(m_plannerIndex))
              ->
              operator()(robot, *m_robotStates.at(robot), 0.001);
    // If the motion is finished, return such that Gazebo does not perform another update for this robot.
    if (m_motionFinished.at(robot)) {
        m_robots.at(robot)->SetEnabled(false);
        return;
    }
    // Option 1: Apply the control by directly setting the velocity. Note that this might bypass the computation of the
    // robot's dynamics. ToDo: Check this.
    for (size_t ii = 0; ii < 7; ++ii) {
        joints.at(ii + 1)->SetVelocity(0, qDotDes[ii]);
    }
    //    // Option 2: Apply the control by directly a PD control with gravity compensation. This enables computation of
    //    the dynamics. std::array<double, 7> Kp{ 3000.0, 3000.0, 3000.0, 3000.0, 3000.0, 3000.0, 3000.0 };
    //    std::array<double, 7> Kd{ 25.0, 30.0, 30.0, 50.0, 8.0, 5.0, 4.0 };
    //    auto g = m_dualArmRosInterface->m_motionFramework->getContextManager()
    //                 .getContext()
    //                 .getRobotModelContainer()
    //                 .getGravityVector(q, 0.73,
    //                     { 0.0, 0.0, M2A::DualArm::PlannerConfig::get().m_distanceFlangeToTCP });
    //    for (size_t ii = 0; ii < 7; ++ii) {
    //        joints.at(ii + 1)->SetForce(0, g[ii] + Kd.at(ii) * (qDotDes[ii] - qDot[ii]));
    //    }

    // In simulation, we assume that the fingers are nearly closed during the motions.
    joints.at(8)->SetPosition(0,
        m_dualArmRosInterface->m_motionFramework->getContextManager()
                .getContext()
                .getGripperDataContainer()
                .m_gripperWidth.at(robot)
            * 0.5);
    joints.at(9)->SetPosition(0,
        m_dualArmRosInterface->m_motionFramework->getContextManager()
                .getContext()
                .getGripperDataContainer()
                .m_gripperWidth.at(robot)
            * 0.5);
}

//! Initialization of the GazeboRobot.
void gazebo::GazeboRobot::initialize()
{
    // Initialize the robots.
    m_robots = { m_world->ModelByName(M2A::DualArm::PlannerConfig::get().m_planningGroupPrefix + "_1"),
        m_world->ModelByName(M2A::DualArm::PlannerConfig::get().m_planningGroupPrefix + "_2") };
    // Generate the robot model that includes the kinematic and dynamic properties of one robot.
    urdf::Model robotModel;
    if (!robotModel.initParam("/dual_arm/single_robot_description")) {
        ROS_ERROR("GazeboRobot.cpp: Could not load the /dual_arm/single_robot_description!");
    }
    // Generate the ROS interface for the dual arm planning framework. Pass a reference to this, as the framework needs
    // a reference to the robot that it should control which is the GazeboRobot itself. Further, pass the robot model:
    // On the real robot, one would load the dynamic model of the FRANKA EMIKA from the controller, i.e. the black
    // control box (see also franka::Model). In simulation, no controller is available and the dynamic models can not be
    // loaded. Therefore, we use the franka_gazebo::ModelKDL that uses dynamic parameters that were identified in
    // "Identification of the Franka Emika Panda Robot With Retrieval of Feasible Parameters Using Penalty-Based
    // Optimization" by: Claudio Gaz, Marco Cognetti, Alexander Oliva, Paolo Robuffo Giordano, Alessandro de Luca. See
    // also the comment in the franka_ros/franka_description/robots/panda_gazebo.xacro.
    m_dualArmRosInterface = std::make_unique<M2A::DualArm::RosInterface>(*m_nh, *this,
        franka_gazebo::ModelKDL(robotModel, M2A::DualArm::PlannerConfig::get().m_planningGroupPrefix + "_link0",
            M2A::DualArm::PlannerConfig::get().m_planningGroupPrefix
                + M2A::DualArm::PlannerConfig::get().m_planningLinkSuffix,
            -1.0));
    // Set up the initial robot states.
    for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
        m_robotModelLoaders.at(ii) = std::make_unique<robot_model_loader::RobotModelLoader>(
            robot_model_loader::RobotModelLoader("/dual_arm/single_robot_description"));
        m_robotModels.at(ii) = m_robotModelLoaders.at(ii)->getModel();
        m_robotStates.at(ii) = std::make_unique<moveit::core::RobotState>(m_robotModels.at(ii));
        // Set default values.
        m_robotStates.at(ii)->setToDefaultValues();
        m_robotStates.at(ii)->setJointGroupPositions(
            M2A::DualArm::PlannerConfig::get().m_planningGroupPrefix, M2A::DualArm::PlannerConfig::get().m_home.at(ii));
        m_robotStates.at(ii)->setJointGroupVelocities(
            M2A::DualArm::PlannerConfig::get().m_planningGroupPrefix, Eigen::Matrix<double, 7, 1>::Zero());
        m_robotStates.at(ii)->update();
    }
    // Communicate the initial robot states to the planning context with the commanded values set to zero.
    for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
        m_dualArmRosInterface->m_motionFramework->setContextManager().setRobotState(
            static_cast<M2A::DualArm::Robot>(ii), *m_robotStates.at(ii),
            m_dualArmRosInterface->m_motionFramework->getContextManager()
                .getContext()
                .getRobotModelContainer()
                .getFrankaModel(),
            { Eigen::Matrix<double, 7, 1>::Zero(), Eigen::Matrix<double, 7, 1>::Zero(),
                Eigen::Matrix<double, 7, 1>::Zero(), Eigen::Matrix<double, 7, 1>::Zero() });
    }
    // The initial gripper widths have to match the double of the values defined in the panda.launch.
    m_dualArmRosInterface->m_motionFramework->setContextManager().setGripperState({ 0.08, 0.08 });
    // Deactivate the robots and set the finished flag.
    for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
        m_robots.at(ii)->SetEnabled(false);
        m_motionFinished.at(ii) = true;
    }
    // Start the Gazebo simulation.
    m_world->SetPaused(false);
    m_initialized = true;
}
