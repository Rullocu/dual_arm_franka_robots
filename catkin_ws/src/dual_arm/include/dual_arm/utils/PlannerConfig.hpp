/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once
#define NUM_OF_ROBOTS 2 // Define the number of robots.
#define NUM_OF_PLANNERS 2 // Define the number of motion planners selected in the planner_config.yaml.

#include "dual_arm/motion_planner/MotionPlannerConfig.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <Eigen/Dense>
#include <ros/node_handle.h>
#include <ros/ros.h>
#include <string>

namespace M2A::DualArm {

//! Forward declaration.
Eigen::Isometry3d posRot2mat(const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation);

//! Global configuration class for the planning in the  dual_arm package.
/*!
 * The configuration class is implemented according to the Meyers' singleton principle. Only one object is created
 * during the runtime of the program.
 * The configuration parameters are kept constant but they are read out from the ROS parameter server at program
 * start during their initialization. Therefore, the getValueFromPlannerYaml(...) template function is implemented.
 */
class PlannerConfig {
public:
    //! Getter for the static PlannerConfig object.
    static PlannerConfig& get()
    {
        static PlannerConfig instance;
        return instance;
    }
    //! Use the default destructor.
    ~PlannerConfig() = default;
    //! Delete the copy constructor (singleton).
    PlannerConfig(const PlannerConfig&) = delete;
    //! Delete the copy assignment operator (singleton).
    PlannerConfig& operator=(const PlannerConfig&) = delete;

private:
    //! Specialized constructor.
    PlannerConfig() = default;

    //! Template function to load values from the parameter server within the planner namespace.
    template <typename T> T getValueFromPlannerYaml(const std::string& variableName)
    {
        T variable;
        std::string fullVariableName = "/dual_arm/planner_config/" + variableName;
        if (!ros::param::get(fullVariableName, variable)) {
            ROS_ERROR_STREAM("Failed to load parameter: " << fullVariableName);
        }
        return variable;
    }

public:
    //! The various planner types that should run in the threads.
    /*!
     * Make sure that the individual planners fit to each other. E.g. do not combine a path planner operating in task
     * space with a trajectory planner operating in joint space.
     */
    const std::vector<MotionPlannerConfig> m_motionPlannerConfigurations = [&]() {
        std::vector<MotionPlannerConfig> configurations;
        auto userInput = getValueFromPlannerYaml<XmlRpc::XmlRpcValue>("motionPlannerConfigs");
        for (int ii = 0; ii < userInput.size(); ++ii) {
            MotionPlannerConfig currentPlanner;
            currentPlanner.m_name = static_cast<std::string>(userInput[ii]["name"]);
            currentPlanner.m_pathPlanner = static_cast<PathPlannerType>((int)userInput[ii]["pathPlanner"]);
            //            XmlRpc::XmlRpcValue pathPostProcessorList = userInput[ii]["pathPostProcessor"];
            //            for (int jj = 0; jj < pathPostProcessorList.size(); ++jj) { // NOLINT
            //                XmlRpc::XmlRpcValue pathPostProcessor = pathPostProcessorList[jj]; // NOLINT
            //                int postProcessorId = static_cast<int>(pathPostProcessor);
            //                currentPlanner.m_pathPostProcessors.emplace_back(static_cast<PathPostProcessorType>(postProcessorId));
            //            }
            currentPlanner.m_trajectoryPlanner
                = static_cast<TrajectoryPlannerType>((int)userInput[ii]["trajectoryPlanner"]);
            currentPlanner.m_motionController
                = static_cast<MotionControllerType>((int)userInput[ii]["motionController"]);
            configurations.emplace_back(currentPlanner);
        }
        return configurations;
    }();

    //! Transformation of robot base frames w.r.t. the defined world frame.
    const std::array<Eigen::Isometry3d, NUM_OF_ROBOTS> m_baseInWorldTransform = [&]() {
        auto yamlTransformations = getValueFromPlannerYaml<XmlRpc::XmlRpcValue>("baseInWorldTransform");
        std::array<Eigen::Isometry3d, NUM_OF_ROBOTS> transformations;
        for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
            Eigen::Vector3d translation{ yamlTransformations[ii]["translation"][0],
                yamlTransformations[ii]["translation"][1], yamlTransformations[ii]["translation"][2] };
            Eigen::AngleAxisd rollAngle(yamlTransformations[ii]["rotation"][0], Eigen::Vector3d::UnitX());
            Eigen::AngleAxisd pitchAngle(yamlTransformations[ii]["rotation"][1], Eigen::Vector3d::UnitY());
            Eigen::AngleAxisd yawAngle(yamlTransformations[ii]["rotation"][2], Eigen::Vector3d::UnitZ());
            Eigen::Quaterniond rotation = yawAngle * pitchAngle * rollAngle;
            transformations.at(ii) = posRot2mat(translation, rotation);
        }
        return transformations;
    }();

    //! Additional allowed collision pairs besides those mentioned in the single/dual_panda.srdf.xacro files.
    const std::vector<std::pair<std::string, std::string>> m_allowedCollisionPairs = [&]() {
        auto configuredCollisionPairs = getValueFromPlannerYaml<XmlRpc::XmlRpcValue>("allowedCollisionPairs");
        std::vector<std::pair<std::string, std::string>> allowedCollisionPairsVector;
        for (int ii = 0; ii < configuredCollisionPairs.size(); ++ii) {
            allowedCollisionPairsVector.emplace_back(
                std::make_pair(std::string(configuredCollisionPairs[ii]["element1"]),
                    std::string(configuredCollisionPairs[ii]["element2"])));
        }
        return allowedCollisionPairsVector;
    }();

    //! Additional allowed collision elements besides those mentioned in the panda_moveit_config files.
    const std::vector<std::string> m_allowedCollisionElement{ getValueFromPlannerYaml<std::vector<std::string>>(
        "allowedCollisionElement") };

    //! Use the SSV library for fast distance computations (in contrast to the PlanningScene modeling).
    /*!
     * Note that MoveIt! planners only work with the PlanningScene (which is an alternative to SSV).
     */
    const bool m_useSSV{ getValueFromPlannerYaml<bool>("useSSV") };

    //! Distance Flange to TCP in [m].
    /*!
     * Throughout the project different fingers mounted to the Panda Hand are used. This parameter
     * specifies the distances between the TCP of the currently used fingers (for which e.g. the grasping poses
     * are calculated by the vision module) to the flange origin which is used by the motion planner for planning.
     */
    const double m_distanceFlangeToTCP{ getValueFromPlannerYaml<double>("distanceFlangeToTCP") };

    //! Home configuration of the robots in [rad].
    const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS> m_home = [&]() {
        std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS> home;
        for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
            home.at(ii) = Eigen::Matrix<double, 7, 1>(
                getValueFromPlannerYaml<std::vector<double>>("home_" + std::to_string(ii + 1)).data());
        }
        return home;
    }();

    //! Suffix of the planning groups for which planning should be done (MoveIt! motion planner).
    /*!
     * For a single arm model the planning group name might be e.g. "panda". For a dual arm model the planning group
     * names might be e.g. "panda_1" and "panda_2". Therefore, we define the prefix "panda" to handle all possible
     * occurrences in the code. Note that the convention for multiple robots is to work with underscores and numbers
     * with numbers starting from 1: "_1", "_2", "_3" etc.
     */
    const std::string m_planningGroupPrefix{ getValueFromPlannerYaml<std::string>("planningGroupPrefix") };

    //! Suffix of the name of the link name for planning.
    /*!
     * When sending commands to the robot via libfranka we can directly access the end-effector. In case of
     * MoveIt!, we plan for "${armID}_link8", e.g. "panda_link8" or "panda_2_link8". Thus, the suffix is "_link8". This
     * frame corresponds to the franka::Frame::kFlange frame in libfranka.
     */
    const std::string m_planningLinkSuffix{ getValueFromPlannerYaml<std::string>("planningLinkSuffix") };

    //! Maximum time for solving a single IK query on position level in [s].
    const double m_maxIkSolvingTime{ getValueFromPlannerYaml<double>("maxIkSolvingTime") };

    //! Maximum attempts to find a feasible IK solution (collision free, within limits).
    const int m_maxIkAttempts{ getValueFromPlannerYaml<int>("maxIkAttempts") };

    //! Threshold for distance computations in [m].
    const double m_thresholdCollisionAvoidance{ getValueFromPlannerYaml<double>("thresholdCollisionAvoidance") };

    //! When a provided task space goal is farther away, joint space planning is triggered instead [m].
    const double m_thresholdTaskSpacePlanning{ getValueFromPlannerYaml<double>("thresholdTaskSpacePlanning") };

    //! Maximum collision free translational workspace distance in [m].
    const double m_maxCollFreeTaskSpaceDistance{ getValueFromPlannerYaml<double>("maxCollFreeTaskSpaceDistance") };

    //! The maximum distance between consecutive waypoints along a OMPL solution path (0.0 means 'ignore').
    const double m_maxCollFreeConfigSpaceDistance{ getValueFromPlannerYaml<double>("maxCollFreeConfigSpaceDistance") };

    //! Minimum number of waypoints to include in an OMPL motion plan (default: 10).
    const int m_minWaypointCount{ getValueFromPlannerYaml<int>("minWaypointCount") };

    //! Flag indicating whether computed OMPL motion plans are also simplified (default: true).
    const bool m_simplifySolutions{ getValueFromPlannerYaml<bool>("simplifySolutions") };

    //! Maximum planning time for MoveIt! planners in [s].
    const double m_maxPathPlannerTime{ getValueFromPlannerYaml<double>("maxPathPlannerTime") };

    //! Minimum joint limits in [rad].
    /*!
     * See the detailed specifications for the FRANKA EMIKA Panda robot
     * <a href="https://frankaemika.github.io/docs/control_parameters.html#constants">here</a>.
     */
    const Eigen::Matrix<double, 7, 1> m_minJointAngleLimit{
        getValueFromPlannerYaml<std::vector<double>>("minJointAngleLimit").data()
    };

    //! Maximum joint limits in [rad].
    /*!
     * See the detailed specifications for the FRANKA EMIKA Panda robot
     * <a href="https://frankaemika.github.io/docs/control_parameters.html#constants">here</a>.
     */
    const Eigen::Matrix<double, 7, 1> m_maxJointAngleLimit{
        getValueFromPlannerYaml<std::vector<double>>("maxJointAngleLimit").data()
    };

    //! Minimum segment duration time in [s].
    const double m_minSegmentDuration{ getValueFromPlannerYaml<double>("minSegmentDuration") };

    //! Joint velocity limits in [rad/s].
    const Eigen::Matrix<double, 7, 1> m_maxJointVelocity = [&]() {
        return Eigen::Matrix<double, 7, 1>(getValueFromPlannerYaml<std::vector<double>>("maxJointVelocity").data());
    }();

    //! Joint acceleration limits in [rad/s^2].
    const Eigen::Matrix<double, 7, 1> m_maxJointAcceleration = [&]() {
        return Eigen::Matrix<double, 7, 1>(getValueFromPlannerYaml<std::vector<double>>("maxJointAcceleration").data());
    }();

    //! Joint jerk limits in [rad/s^3].
    const Eigen::Matrix<double, 7, 1> m_maxJointJerk = [&]() {
        return Eigen::Matrix<double, 7, 1>(getValueFromPlannerYaml<std::vector<double>>("maxJointJerk").data());
    }();

    //! Joint torque limits in [Nm].
    const Eigen::Matrix<double, 7, 1> m_maxJointTorque = [&]() {
        return Eigen::Matrix<double, 7, 1>(getValueFromPlannerYaml<std::vector<double>>("maxJointTorque").data());
    }();

    //! Translational task space velocity limit in [m/s].
    const double m_maxTransVelTS{ getValueFromPlannerYaml<double>("maxTransVelTS") };

    //! Rotational task space velocity limit in [rad/s].
    const double m_maxRotVelTS{ getValueFromPlannerYaml<double>("maxRotVelTS") };

    //! Translational task space acceleration limit in [m/s^2].
    const double m_maxTransAccTS{ getValueFromPlannerYaml<double>("maxTransAccTS") };

    //! Rotational task space acceleration limit in [rad/s^2].
    const double m_maxRotAccTS{ getValueFromPlannerYaml<double>("maxRotAccTS") };

    //! Translational task space jerk limit in [m/s^3].
    const double m_maxTransJerkTS{ getValueFromPlannerYaml<double>("maxTransJerkTS") };

    //! Rotational task space jerk limit in [rad/s^3].
    const double m_maxRotJerkTS{ getValueFromPlannerYaml<double>("maxRotJerkTS") };

    //! Gain factor applied to the error in task space during drift compensation in automatic supervisory control.
    const double m_gainDriftCompensation{ getValueFromPlannerYaml<double>("gainDriftCompensation") };
};
} // namespace M2A::DualArm
