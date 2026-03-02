/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/utils/PlannerConfig.hpp"
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <moveit/collision_detection/collision_common.h>
#include <ompl/base/ScopedState.h>
#include <ompl/base/SpaceInformation.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <sensor_msgs/JointState.h>
#include <string>
#include <vector>

namespace M2A::DualArm {
//! Enumerate class to identify which robot configuration is used.
enum Robot { first, second, dual };

//! Get the corresponding string of the M2A::DualArm::Robot class.
/*!
 * Within in the xacro files, the dual arm configuration is indicated by suffix "_12".
 *
 * @param robot Robot configuration that should be converted to a string.
 * @return String representation of the robot configuration.
 */
std::string toString(const Robot& robot);

//! Convert a seven DoF Eigen matrix to a std::array.
std::array<double, 7> eigen2stdArray(const Eigen::Matrix<double, 7, 1>& vector);

//! Convert a std::array with seven entries to a corresponding Eigen matrix.
Eigen::Matrix<double, 7, 1> stdArray2Eigen(const std::array<double, 7>& vector);

//! Convert a std::array with 49 entries in column major to a corresponding Eigen matrix.
Eigen::Matrix<double, 7, 7> stdArray2Eigen(const std::array<double, 49>& matrix);

//! Convert a std::vector with seven entries to a corresponding Eigen matrix.
Eigen::Matrix<double, 7, 1> stdVector2Eigen(const std::vector<double>& vector);

//! Convert a seven DoF Eigen matrix to a std::vector.
std::vector<double> eigen2stdVector(const Eigen::Matrix<double, 7, 1>& vector);

//! Convert position and orientation to a homogeneous transformation matrix.
Eigen::Isometry3d posRot2mat(const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation);

//! Convert a homogeneous transformation matrix to position and orientation.
std::pair<Eigen::Vector3d, Eigen::Quaterniond> mat2posRot(const Eigen::Isometry3d& matrix);

//! Helper function to transform an OMPL state to an Eigen matrix.
/*!
 * @tparam N Length of the Eigen vector.
 * @param state OMPL representation of a vector.
 * @return Eigen matrix of the state values.
 */
template <size_t N> Eigen::Matrix<double, N, 1> omplState2Eigen(const ompl::base::State* state);

//! Helper function to transform an OMPL state to an Eigen matrix.
/*!
 * @tparam N Length of the Eigen vector.
 * @param vec Values of the Eigen vector.
 * @return OMPL state representation of the Eigen vector.
 */
template <size_t N>
ompl::base::ScopedState<ompl::base::StateSpace> eigen2omplState(
    const std::shared_ptr<ompl::base::SpaceInformation>& si, const Eigen::Matrix<double, N, 1>& vec);

//! Get joint state message for a single robot based on provided joint angles.
/*!
 * @param robotName Name of the robot whose joint states are published.
 * @param q Joint angles in Eigen format [rad].
 * @param gripperWidth Current gripper width [m].
 * @return ROS JointState message.
 */
sensor_msgs::JointState getSingleJointStateMessage(
    const std::string& robotName, const Eigen::Matrix<double, 7, 1>& q, double gripperWidth);

//! Get joint state message for a dual robot based on provided joint angles.
/*!
 * @param robotName Name of the robot whose joint states are published.
 * @param q Joint angles in Eigen format [rad].
 * @param gripperWidth Current gripper width [m].
 * @return ROS JointState message.
 */
sensor_msgs::JointState getDualJointStateMessage(const std::array<std::string, NUM_OF_ROBOTS>& robotNames,
    const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs,
    const std::array<double, NUM_OF_ROBOTS>& gripperWidths);

//! Transforms poses for the TCP w.r.t. the base into poses of the panda_link8, i.e. flange, w.r.t. the base.
/*!
 * \param [in] tcpPose Pose of the TCP given w.r.t. the base.
 * \return Pose of the flange w.r.t. robot's base.
 */
Eigen::Isometry3d tcpToFlangeTransform(const Eigen::Isometry3d& tcpPose);

//! Transforms poses w.r.t. the world into poses w.r.t. the robot base.
/*!
 * \param [in] robot ID of the concerning robot.
 * \param [in] poseInWorld Pose given w.r.t. the world.
 * \return Pose w.r.t. the robot base.
 */
Eigen::Isometry3d worldToBaseTransform(const Robot& robot, const Eigen::Isometry3d& poseInWorld);

//! Helper function to print the collision information after the collision check to the console.
/*!
 * @param result Collision result whose information is printed to the console.
 */
void printCollisionInfo(const collision_detection::CollisionResult& result);

//! Helper function to print the distance information after the distance calculation to the console.
/*!
 * @param request Distance request whose information is printed to the console.
 * @param result Distance result whose information is printed to the console.
 */
void printDistanceInfo(
    const collision_detection::DistanceRequest& request, const collision_detection::DistanceResult& result);

//! Compute the pseudo inverse of a matrix efficiently.
/*!
 * Taken from https://armarx.humanoids.kit.edu/pinv_8hh_source.html.
 */
Eigen::MatrixXd pseudoInverse(const Eigen::MatrixXd& a, double epsilon = std::numeric_limits<double>::epsilon());
} // namespace M2A::DualArm

//! Helper function to transform an OMPL state to an Eigen matrix.
template <size_t N> Eigen::Matrix<double, N, 1> M2A::DualArm::omplState2Eigen(const ompl::base::State* state)
{
    Eigen::Matrix<double, N, 1> matrix = Eigen::Matrix<double, N, 1>::Zero();
    for (int ii = 0; ii < N; ++ii) {
        matrix[ii] = state->as<ompl::base::RealVectorStateSpace::StateType>()->values[ii];
    }
    return matrix;
}

//! Helper function to transform an OMPL state to an Eigen matrix.
template <size_t N>
ompl::base::ScopedState<ompl::base::StateSpace> M2A::DualArm::eigen2omplState(
    const std::shared_ptr<ompl::base::SpaceInformation>& si, const Eigen::Matrix<double, N, 1>& vec)
{
    ompl::base::ScopedState<> state(si);
    for (int ii = 0; ii < N; ++ii) {
        state[ii] = vec[ii];
    }
    return state;
}
