/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/AddEnvironment.h"
#include "dual_arm/CoordMoveJS.h"
#include "dual_arm/CoordMoveTS.h"
#include "dual_arm/Grasp.h"
#include "dual_arm/motion_framework/MotionFramework.hpp"
#include "dual_arm/robot/RobotInterface.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <franka_hw/model_base.h>
#include <memory>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <ros/ros.h>
#include <vector>

namespace M2A::DualArm {
//! ROS interface for the dual arm setup.
/*!
 * The RosInterface composes:
 *      * ROS services for other modules (CoordMoveJS.srv etc.)
 *      * MotionFramework that composes the ContextManager (with the Context) and the MotionPlanners (composed by the
 *        PathPlanner, TrajectoryPlanner and MotionController)
 *      * RobotInterface: Interface to either the two FRANKA EMIKA robots or their Gazebo simulation.
 */
class RosInterface {
public:
    //! Specialized constructor.
    /*!
     * Advertises the servers and publishers.
     *
     * @param nh Reference to the handle of the process' node.
     * @param robotInterface Interface to an either simulated or a real robot.
     * @param robotModel Kinematic and dynamic robot model provided by FRANKA FCI or Gazebo.
     */
    explicit RosInterface(ros::NodeHandle& nh, RobotInterface& robotInterface, franka_hw::ModelBase&& robotModel);

    //! Motion planning framework used to plan Controls based on provided Tasks.
    /*!
     * Public, as the GazeboRobot needs to set RobotStates in the ContextManager.
     */
    std::unique_ptr<MotionFramework> m_motionFramework{ nullptr };

private:
    //! Interface to either real robots or Gazebo simulations.
    RobotInterface& m_robotInterface;

    //! Loader objects that look up the robot description on the ROS parameter server and construct a RobotModel.
    /*!
     * Used for the \ref m_robotModels. The loader objects need to exist as long as their loaded robot models.
     *
     * Note on the used robot models:
     * The following robot descriptions are uploaded to the ROS parameter server at program start. See also the
     * corresponding comments in the dual_arm_framework.launch:
     *  * "/dual_arm/single_robot_description" and "/dual_arm/single_robot_description_semantic":
     *    These descriptions are used for the RobotModelContainers (main thread and all motion planners). Further, they
     *    are used for the RobotStates in the RobotInterfaces, to communicate the current simulated/real robot states.
     *    Both robots are controlled separately and they use their own single_robot_description.
     *  * "/dual_arm/dual_robot_description" and "/dual_arm/dual_robot_description_semantic":
     *    These descriptions are used for the PlanningScene within the EnvironmentModelContainers, i.e. for the
     *    collision computations. The PlanningScene does only allow for one robot. To also check in between both robots,
     *    they have to be combined into one "big" robot with twice the amount of DoFs. The dual_robot_description
     *    combines both robots. For centralized planning approaches of the two arms and e.g. for MoveIt!-based planners,
     *    these descriptions are also included in the RobotModelContainers in addition to the single arm robot model.
     *  * "/dual_arm/robot_1/robot_description": [exists only in simulation]
     *    This description is used for the robot_model_spawner of the gazebo_ros package to spawn the first robot. It
     *    does not need the semantics as no collision checks etc. are performed. Instead, Gazebo requires the inertia
     *    parameters which are set by the "gazebo:=true" input parameter within the panda.launch.
     *  * "/dual_arm/robot_2/robot_description": [exists only in simulation]
     *    This description is used for the robot_model_spawner of the gazebo_ros package to spawn the second robot. It
     *    does not need the semantics as no collision checks etc. are performed. Instead, Gazebo requires the inertia
     *    parameters which are set by the "gazebo:=true" input parameter within the panda.launch.
     */
    std::vector<robot_model_loader::RobotModelLoader> m_robotModelLoaders;

    //! Container holding the kinematic robot models that are required e.g. for the RobotModelContainer.
    /*!
     * The models are generated using the robot_model_loader::RobotModelLoader (see \ref m_robotModelLoaders).
     * Amount of robot models that need to be loaded: Each planning thread in the \ref m_motionFramework needs a
     * separate robot model for its EnvironmentModelContainer and its RobotModelContainer. Further, the main thread
     * needs both of them.
     */
    std::vector<robot_model::RobotModelPtr> m_robotModels;

    //! Callback function of the \ref m_coordMoveJSServer.
    /*!
     * Moves both robots along path waypoints defined in configuration space.
     *
     * @param req Service request information as defined in the *.srv file.
     * @param res Service response information as defined in the *.srv file.
     * @return Returns always true to indicate a successful service call (though the service itself might have failed).
     */
    bool coordMoveJSServiceCallback(dual_arm::CoordMoveJS::Request& req, dual_arm::CoordMoveJS::Response& res);

    // clang-format off
    //! Callback function of the \ref m_coordMoveTSServer.
    /*!
     * Moves both robots along path waypoints defined in task space.
     *
     * Note that the input poses are desired TCP poses w.r.t. the world frame. That is, two additional transformations
     * have to be applied:
     *    * The desired poses for the TCPs must be transformed to poses for the robot flanges as planning is done for
     *      the robot flanges.
     *    * The poses w.r.t. the world have to be transformed to poses w.r.t. the individual robot bases as all inter-
     *      faces (e.g. FCI, Gazebo etc.) provide feedback information w.r.t. the robot bases only.
     *
     * See RosInterface::coordMoveJSServiceCallback(dual_arm::CoordMoveJS::Request& req, dual_arm::CoordMoveJS::Response& res) for parameter descriptions.
     */
    bool coordMoveTSServiceCallback(dual_arm::CoordMoveTS::Request& req, dual_arm::CoordMoveTS::Response& res);

    //! Callback function of the \ref m_addEnvironmentServer.
    /*!
     * Adds collision elements to the environment model based on definitions in a YAML file.
     *
     * See RosInterface::coordMoveJSServiceCallback(dual_arm::CoordMoveJS::Request& req, dual_arm::CoordMoveJS::Response& res) for parameter descriptions.
     */
    bool addEnvironmentCallback(dual_arm::AddEnvironment::Request& req, dual_arm::AddEnvironment::Response& res);

    //! Callback function of the \ref m_graspServer.
    /*!
     * Performs a grasp or opens the grippers.
     *
     * See RosInterface::coordMoveJSServiceCallback(dual_arm::CoordMoveJS::Request& req, dual_arm::CoordMoveJS::Response& res) for parameter descriptions.
     */
    bool graspServiceCallback(dual_arm::Grasp::Request& req, dual_arm::Grasp::Response& res);

    // clang-format on

    //! Callback function for the \ref m_publisherTimer.
    /*!
     * It is continuously called to publish the current joint states and the planning scene state. Make sure, that the
     * \ref m_motionFramework has been completely initialized before calling the \ref m_publisherTimer the first time.
     * Else, read access to uninitialized robot states etc. would crash the program.
     */
    void publisherTimerCallback(const ros::TimerEvent& timerEvent) const;

    //! ROS server to move both robots in parallel in joint space.
    ros::ServiceServer m_coordMoveJSServer;

    //! ROS server to move both robots in parallel in task space.
    ros::ServiceServer m_coordMoveTSServer;

    //! ROS server to add an object to the environment.
    ros::ServiceServer m_addEnvironmentServer;

    //! ROS server to perform a grasp.
    ros::ServiceServer m_graspServer;

    //! Publishers of the joint states for both robots.
    std::array<ros::Publisher, NUM_OF_ROBOTS> m_jointStatePublishers;

    //! Publisher of the planning scene.
    ros::Publisher m_planningScenePublisher;

    //! Publisher of the SSV scene.
    ros::Publisher m_ssvScenePublisher;

    //! Schedules the \ref publisherTimerCallback to be triggered continuously.
    ros::Timer m_publisherTimer;

    //! Read out environment objects of a defined environment in a YAML file.
    /*!
     * A defined environment may consist several environment objects (M2A::DualArm::Object) which themselves
     * consist several shapes (shapes::Shape).
     *
     * \param [in] envInRobotBase Pose of the environment w.r.t. the world frame.
     * \param [in] name Name of the YAML file that needs to be read out.
     * \return Container with all collision objects forming the defined environment.
     */
    std::vector<Object> getEnvironmentFromYaml(const Eigen::Isometry3d& envInRobotBase, const std::string& name);
};
} // namespace M2A::DualArm
