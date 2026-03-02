/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/robot/RobotInterface.hpp"
#include "dual_arm/ros_interface/RosInterface.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <franka_gazebo/model_kdl.h>
#include <functional>
#include <gazebo/common/common.hh>
#include <gazebo/physics/physics.hh>
#include <memory>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <sdf/sdf.hh>
#include <urdf/model.h>
#include <utility>

namespace gazebo {
//! Wrapper for the two robots simulated in Gazebo that are simulated based on a Gazebo WorldPlugin.
/*!
 * Inherits from gazebo::WorldPlugin to implement the simulation of both robot arms in one plugin. If the simulation of
 * both arms was implemented using gazebo::ModelPlugin (instead of gazebo::WorldPlugin), the concurrent control of both
 * arms could not be implemented in one file. The implementation of the gazebo::WorldPlugin follows
 * https://gazebosim.org/tutorials?tut=plugins_hello_world&cat=write_plugin.
 *
 * Further, inherits the M2A::DualArm::RobotInterface to implement the RobotInterface required for the sending the
 * commands from the M2A::DualArm::MotionFramework to the simulated robots according to the service callbacks, e.g.
 * move(const M2A::DualArm::MotionFramework& motionFramework, unsigned int plannerIndex).
 *
 * Finally, the GazeboRobot has a M2A::DualArm::RosInterface, i.e. the \ref m_dualArmRosInterface. The GazeboRobot is
 * loaded as a plugin from within Gazebo. Thus, it runs in the "gazebo" node. We also need to provide the services of
 * the dual_arm package (e.g. M2A::DualArm::RosInterface::m_coordMoveJointSpaceServer) from within this node. Thus, we
 * implement the RosInterface to our dual arm planning logic as a member of the two simulated robots, i.e. the
 * GazeboRobot.
 */
class GazeboRobot : public WorldPlugin, public M2A::DualArm::RobotInterface {
public:
    //! Virtual Destructor.
    virtual ~GazeboRobot() = default;

    //! Called when a Plugin is first created, and after the World has been loaded. The function should not be blocking.
    /*!
     * @param world Pointer the World.
     * @param sdf Pointer the the SDF element of the plugin.
     */
    void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override;

    // clang-format off
    //! Executes a motion using a defined motion controller.
    /*!
     * @copydetails M2A::DualArm::RobotInterface::move(const MotionFramework& motionFramework, unsigned int plannerIndex)
     */
    bool move(const M2A::DualArm::MotionFramework& motionFramework, unsigned int plannerIndex) override;

    //! Opens the grippers to a given width.
    /*!
     * @copydetails RobotInterface::openGripper(ContextManager& contextManager, const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths).
     */
    bool openGripper(M2A::DualArm::ContextManager& contextManager, const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths) override;

    //! Grasps objects with the grippers.
    /*!
     * @copydetails RobotInterface::grasp(ContextManager& contextManager, const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths, double epsilon).
     */
    bool grasp(M2A::DualArm::ContextManager& contextManager, const std::array<std::optional<double>, NUM_OF_ROBOTS>& widths, double epsilon) override;
    // clang-format on

    //! Update method that gets called at every Gazebo simulation time step.
    void onUpdate();

private:
    //! ROS interface for the dual arm planning framework.
    /*!
     * The RosInterface composes the RobotInterface, the RobotModelPtr and the MotionFramework. It is a member of the
     * GazeboRobot so that its ROS interfaces are loaded in the "gazebo" ROS node when the plugin is loaded.
     */
    std::unique_ptr<M2A::DualArm::RosInterface> m_dualArmRosInterface{ nullptr };

    //! Node handle to the "gazebo" ROS node which loads the GazeboRobot plugin.
    std::unique_ptr<ros::NodeHandle> m_nh{ nullptr };

    //! Pointer to the Gazebo world that is loaded at program start.
    physics::WorldPtr m_world = nullptr;

    //! Pointer to Gazebo's update event connection.
    event::ConnectionPtr m_updateConnection = nullptr;

    //! Planner index of the current M2A::DualArm::MotionPlanner whose stored trajectory needs to be executed.
    unsigned int m_plannerIndex{ 0 };

    //! Flag that indicates whether the two trajectories of \ref m_plannerIndex are finished.
    std::array<bool, NUM_OF_ROBOTS> m_motionFinished{ true, true };

    //! Container for both simulated robots.
    std::array<physics::ModelPtr, NUM_OF_ROBOTS> m_robots = { nullptr, nullptr };

    //! Robot model loaders required to create \ref m_robotStates.
    /*!
     * Implemented as unique_ptr for initialization at runtime. Else, the default constructor would be called that uses
     * a wrong robot_description parameter which results in error outputs in the terminal.
     */
    std::array<std::unique_ptr<robot_model_loader::RobotModelLoader>, NUM_OF_ROBOTS> m_robotModelLoaders;

    //! Robot models required to create \ref m_robotStates.
    std::array<robot_model::RobotModelPtr, NUM_OF_ROBOTS> m_robotModels;

    //! Robot states of both robots that are are used as inputs to the control functions.
    /*!
     * Follows the logic of franka::Robot::control(...) functions: the franka::RobotStates is an input to the control
     * function so that the current robot state can be used for control. In simulation, the moveit::core::RobotState is
     * and input to the control for the same reason.
     */
    std::array<std::unique_ptr<moveit::core::RobotState>, NUM_OF_ROBOTS> m_robotStates;

    //! Boolean flag used for lazy initialization.
    /*!
     * The GazeboRobot is loaded as a world plugin in Gazebo. It controls both robots. This plugin needs a
     * postprocessing initialization step which needs to be done after all packages are loaded correctly. For instance,
     * during the initialization, the URDF model is loaded from the ROS parameter server. Thus, these have to exists
     * before the initialization.
     */
    bool m_initialized{ false };

    //! Simulate the robot motion.
    /*!
     * Gets called with every onUpdate() call, i.e. with every Gazebo simulation time step. Both robots are controlled
     * separately as it is also the case in the real world with the two franka::Robot::control(...) threads.
     *
     * @param robot ID of the robot that should simulated the next time step.
     */
    void control(const M2A::DualArm::Robot& robot);

    //! Initialization of the GazeboRobot.
    /*!
     * Loads the URDF for the robots and generates their instances. Sets the initial robot state.
     *
     * See gazebo::GazeboRobot::m_initialized.
     */
    void initialize();
};
// Register the WorldPlugin with the simulator using the macro.
GZ_REGISTER_WORLD_PLUGIN(GazeboRobot)
} // namespace gazebo
