/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/utils/ContextConsumer.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <array>
#include <boost/scoped_ptr.hpp>
#include <dynamic_reconfigure/BoolParameter.h>
#include <dynamic_reconfigure/Config.h>
#include <dynamic_reconfigure/DoubleParameter.h>
#include <dynamic_reconfigure/IntParameter.h>
#include <dynamic_reconfigure/Reconfigure.h>
#include <memory>
#include <moveit/kinematic_constraints/utils.h>
#include <moveit/planning_interface/planning_interface.h>
#include <mutex>
#include <pluginlib/class_loader.h>
#include <ros/console.h>
#include <string>
#include <vector>

namespace M2A::DualArm {
//! Path planner acting in configuration space.
/*!
 * Loads a MoveIt! planner. The default path planner may be set within the dual_arm/config/ompl_planning.yaml. To do so,
 * insert e.g.:
 *  $(arg robot_name):
 *      default_planner_config: RRTstarkConfigDefault
 *      planner_configs:
 *          - SBLkConfigDefault
 *          - ESTkConfigDefault
 *          - RRTstarkConfigDefault
 *
 * Note that this class may be used both for centralized and decentralized planning depending on the template parameter.
 *
 * @tparam N Size of the configuration space (e.g. 14 for a dual arm planning setup with two FRANKA EMIKA robots).
 */
template <size_t N> class MoveItPlannerJS final : public ContextConsumer {
public:
    //! Specialized constructor.
    /*!
     * @param context Context used for planning.
     * @param robot Robot for which the path planner should plan paths.
     */
    explicit MoveItPlannerJS(const Context& context, const Robot& robot);

    //! Virtual destructor.
    ~MoveItPlannerJS() final = default;

    //! Plan in configuration space.
    /*!
     * @param waypoints Configuration space waypoints to plan through.
     * @return Path through the given waypoints.
     */
    std::vector<Eigen::Matrix<double, N, 1>> plan(const std::vector<Eigen::Matrix<double, N, 1>>& waypoints) const;

    //! Get the name of the path planner.
    std::string getName() const { return "MoveItPlannerJS"; }

private:
    //! Robot for which the path planner plans for.
    const Robot m_robot;

    //! Smart pointer owning the planner.
    /*!
     * The planning_interface::PlannerManager is the base class of the MoveIt! planner. During construction of
     * the class a specific motion planner (e.g. OMPL) is stored within this smart pointer based on the
     * configurations chosen. This object is loaded into the smart pointer via a plugin loader. The planner
     * instance its then initialized with the robot model stored in the RobotModelContainer. Note that MoveIt! planners
     * work in conjunction with a PlanningContext and PlanningScene. These, however can not include two separate robots
     * but only one big robot model. Therefore, this planners operates on dual arm robot models and not on single arm
     * robot models.
     */
    planning_interface::PlannerManagerPtr m_planner;

    //! Flag that ensures that among all MoveItPlannerJS instances, the configureMotionPlanner() function is only called
    //! once.
    inline static std::once_flag m_initializationFlag;

    //! Initialize the MoveIt! based planner with the custom defined parameters.
    /*!
     * Configure the dynamic reconfigurable parameters for the OMPL interface with the custom values defined in the
     * PlannerConfig.
     *
     * @param robot Robot ID for which the motion planner has to be configured.
     * @return Success flag.
     */
    static bool configureMotionPlanner(const auto& robot);
};
} // namespace M2A::DualArm

//! Specialized constructor.
template <size_t N>
M2A::DualArm::MoveItPlannerJS<N>::MoveItPlannerJS(const Context& context, const Robot& robot)
    : m_robot{ robot }
{
    // Load the configured motion planner via the ROS plugin methodology.
    static boost::scoped_ptr<pluginlib::ClassLoader<planning_interface::PlannerManager>> plannerPluginLoader;
    plannerPluginLoader.reset(new pluginlib::ClassLoader<planning_interface::PlannerManager>(
        "moveit_core", "planning_interface::PlannerManager"));
    m_planner.reset(plannerPluginLoader->createUnmanagedInstance("ompl_interface/OMPLPlanner"));
    // Initialize the stored planner. Note that the second input parameters is a namespace string. It is assumed that
    // any exposed ROS functionality or required ROS parameters are namespaced by this input parameter. THUS MAKE SURE
    // THAT THE ompl_planning.yaml IS LOADED IN THE CORRECT NAMESPACE FOR THIS ROBOT.
    m_planner->initialize(context.getRobotModelContainer().getDualRobotModel(),
        "/dual_arm/" + PlannerConfig::get().m_planningGroupPrefix + "_" + toString(robot) + "/");
    // Set the context of the planner which is a ContextConsumer.
    setContext(context);
}

//! Planning function for a coordinated task in joint space.
template <size_t N>
std::vector<Eigen::Matrix<double, N, 1>> M2A::DualArm::MoveItPlannerJS<N>::plan(
    const std::vector<Eigen::Matrix<double, N, 1>>& waypoints) const
{
    // Initialize the MoveIt! Planner. Has to be done only once for all instantiated MoveItPlannerJS.
    bool properInitialized = true;
    std::call_once(
        m_initializationFlag, [this, &properInitialized]() { properInitialized = configureMotionPlanner(m_robot); });

    if (!properInitialized) {
        ROS_ERROR("MoveItPlannerJS.hpp: Failed to configure the motion planner.");
        return {};
    }
    // MoveIt! can not deal with several waypoints.
    if (waypoints.size() > 1) {
        ROS_WARN("MoveItPlannerJS.hpp: Not able to solve a motion query that consists of several waypoints.");
        return {};
    }
    planning_interface::MotionPlanRequest request;
    request.group_name = PlannerConfig::get().m_planningGroupPrefix + "_" + toString(m_robot);
    // Define the goal constraint.
    request.goal_constraints.clear();
    request.goal_constraints.reserve(1);
    robot_state::RobotState goalState(getContext()->getRobotModelContainer().getDualRobotModel());
    goalState.setJointGroupPositions(
        PlannerConfig::get().m_planningGroupPrefix + "_" + toString(m_robot), waypoints.front());
    request.goal_constraints.emplace_back(kinematic_constraints::constructGoalConstraints(goalState,
        getContext()->getRobotModelContainer().getDualRobotModel()->getJointModelGroup(
            PlannerConfig::get().m_planningGroupPrefix + "_" + toString(m_robot))));
    request.allowed_planning_time = PlannerConfig::get().m_maxPathPlannerTime;
    // Define the planning volume.
    request.workspace_parameters.min_corner.x = -1.5;
    request.workspace_parameters.min_corner.y = -1.5;
    request.workspace_parameters.min_corner.z = -1.5;
    request.workspace_parameters.max_corner.x = -1.5;
    request.workspace_parameters.max_corner.y = -1.5;
    request.workspace_parameters.max_corner.z = -1.5;
    // Update the robot configuration in the environment model with the current robot state.
    bool validInitialState = N == 7 ? getContext()->getEnvironmentModelContainer().isValid(
                                 m_robot, getContext()->getRobotDataContainer().getQ(m_robot))
                                    : getContext()->getEnvironmentModelContainer().isValid(
                                        { getContext()->getRobotDataContainer().getQ(Robot::first),
                                            getContext()->getRobotDataContainer().getQ(Robot::second) });
    if (!validInitialState) {
        ROS_WARN("MoveItPlannerJS.hpp: Start state of the robot not valid.");
        return {};
    }
    // Solve the motion plan request.
    std::shared_ptr<const planning_scene::PlanningScene> planningScene
        = getContext()->getEnvironmentModelContainer().getPlanningScene();
    if (!planningScene) {
        ROS_ERROR_STREAM(
            "MoveItPlannerJS.hpp: This environment modeling is not supported by MoveIt! planners. For MoveIt! "
            "planners, environment models based on PlanningScene are required and not e.g. based on the SSV library.");
        return {};
    }
    if (N == 7) {
        // Set the allowed collision information for the given robot.
        getContext()->getEnvironmentModelContainer().setAllowedCollisionInfo(
            m_robot == Robot::first ? Robot::second : Robot::first);
    }
    planning_interface::MotionPlanResponse response;
    m_planner->getPlanningContext(planningScene, request, response.error_code_)->solve(response);
    if (N == 7) {
        // Reset the allowed collision information.
        getContext()->getEnvironmentModelContainer().resetAllowedCollisionInfo();
    }
    if (response.error_code_.val != response.error_code_.SUCCESS) {
        ROS_ERROR_STREAM("MoveItPlannerJS.hpp: Could not compute a plan and terminated with error code: "
            << response.error_code_ << ".");
        return {};
    }
    // Get the waypoints.
    const unsigned int numWaypoints = response.trajectory_->getWayPointCount();
    std::vector<Eigen::Matrix<double, N, 1>> path;
    path.reserve(numWaypoints);
    for (size_t ii = 0; ii < numWaypoints; ++ii) {
        Eigen::VectorXd jointAngles;
        response.trajectory_->getWayPoint(ii).copyJointGroupPositions(
            PlannerConfig::get().m_planningGroupPrefix + "_" + toString(m_robot), jointAngles);
        path.emplace_back(jointAngles);
    }
    return path;
}

//! Initialize the MoveIt! based planner with the custom defined parameters.
template <size_t N> bool M2A::DualArm::MoveItPlannerJS<N>::configureMotionPlanner(const auto& robot)
{
    // Initialized the service call parameters.
    dynamic_reconfigure::ReconfigureRequest confReq;
    dynamic_reconfigure::ReconfigureResponse confRes;
    dynamic_reconfigure::Config conf;
    // Simplify solutions.
    dynamic_reconfigure::BoolParameter simplifySolutionParameter;
    simplifySolutionParameter.name = "simplify_solutions";
    simplifySolutionParameter.value = PlannerConfig::get().m_simplifySolutions;
    conf.bools.push_back(simplifySolutionParameter);
    // Minimum waypoint count.
    dynamic_reconfigure::IntParameter minWaypointParameter;
    minWaypointParameter.name = "minimum_waypoint_count";
    minWaypointParameter.value = PlannerConfig::get().m_minWaypointCount;
    conf.ints.push_back(minWaypointParameter);
    // Maximum waypoint distance.
    dynamic_reconfigure::DoubleParameter maxWaypointDistParameter;
    maxWaypointDistParameter.name = "maximum_waypoint_distance";
    maxWaypointDistParameter.value = PlannerConfig::get().m_maxCollFreeConfigSpaceDistance;
    conf.doubles.push_back(maxWaypointDistParameter);
    // Call the service.
    confReq.config = conf;
    // Wait for maximum one second.
    if (!ros::service::waitForService(
            "/dual_arm/" + PlannerConfig::get().m_planningGroupPrefix + "_" + toString(robot) + "/ompl/set_parameters",
            1000.0)) {
        ROS_ERROR("MoveItPlannerJS.hpp: Service to parameterize the MoveIt! motion planner not available!");
        return false;
    }
    if (!ros::service::call(
            "/dual_arm/" + PlannerConfig::get().m_planningGroupPrefix + "_" + toString(robot) + "/ompl/set_parameters",
            confReq, confRes)) {
        ROS_ERROR("MoveItPlannerJS.hpp: Could not call the service to parameterize the MoveIt! motion planner!");
        return false;
    }
    ROS_INFO("MoveItPlannerJS.hpp: Successfully configured the OMPL motion planners: ");
    for (const auto& setting : confRes.config.ints) {
        ROS_INFO_STREAM(setting.name << ": " << setting.value);
    }
    for (const auto& setting : confRes.config.bools) {
        ROS_INFO_STREAM(setting.name << ": " << static_cast<int>(setting.value));
    }
    for (const auto& setting : confRes.config.doubles) {
        ROS_INFO_STREAM(setting.name << ": " << setting.value);
    }
    return true;
}
