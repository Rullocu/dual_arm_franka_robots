/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/utils/utility_functions.hpp"
#include "dual_arm/utils/PlannerConfig.hpp"
#include <geometric_shapes/shapes.h>
#include <moveit/collision_detection/collision_matrix.h>

//! Get the corresponding string of the M2A::DualArm::Robot class.
std::string M2A::DualArm::toString(const Robot& robot)
{
    switch (robot) {
    case Robot::first:
        return "1";
    case Robot::second:
        return "2";
    case Robot::dual:
        return "12";
    }
    return "error";
}

//! Convert a seven DoF Eigen matrix to a std::array.
std::array<double, 7> M2A::DualArm::eigen2stdArray(const Eigen::Matrix<double, 7, 1>& vector)
{
    return std::array<double, 7>{ vector[0], vector[1], vector[2], vector[3], vector[4], vector[5], vector[6] };
}

//! Convert a std::array with seven entries to a corresponding Eigen matrix.
Eigen::Matrix<double, 7, 1> M2A::DualArm::stdArray2Eigen(const std::array<double, 7>& vector)
{
    return (
        Eigen::Matrix<double, 7, 1>() << vector[0], vector[1], vector[2], vector[3], vector[4], vector[5], vector[6])
        .finished();
}

//! Convert a std::array with 49 entries in column major to a corresponding Eigen matrix.
Eigen::Matrix<double, 7, 7> M2A::DualArm::stdArray2Eigen(const std::array<double, 49>& matrix)
{
    return Eigen::Map<Eigen::Matrix<double, 7, 7, Eigen::StorageOptions::ColMajor>>(const_cast<double*>(matrix.data()));
}

//! Convert a std::vector with seven entries to a corresponding Eigen matrix.
Eigen::Matrix<double, 7, 1> M2A::DualArm::stdVector2Eigen(const std::vector<double>& vector)
{
    assert(vector.size() == 7
        && "utility_functions.cpp: Conversion of a std::vector of different size than seven to Eigen not possible!");
    return (
        Eigen::Matrix<double, 7, 1>() << vector[0], vector[1], vector[2], vector[3], vector[4], vector[5], vector[6])
        .finished();
}

//! Convert a seven DoF Eigen matrix to a std::vector.
std::vector<double> M2A::DualArm::eigen2stdVector(const Eigen::Matrix<double, 7, 1>& vector)
{
    return std::vector<double>{ vector[0], vector[1], vector[2], vector[3], vector[4], vector[5], vector[6] };
}

//! Convert position and orientation to a homogeneous transformation matrix.
Eigen::Isometry3d M2A::DualArm::posRot2mat(const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation)
{
    Eigen::Isometry3d matrix;
    matrix.setIdentity();
    matrix.translation() = position;
    matrix.linear() = orientation.normalized().toRotationMatrix();
    return matrix;
}

//! Convert a homogeneous transformation matrix to position and orientation.
std::pair<Eigen::Vector3d, Eigen::Quaterniond> M2A::DualArm::mat2posRot(const Eigen::Isometry3d& matrix)
{
    Eigen::Vector3d position = matrix.translation();
    Eigen::Quaterniond rotation = Eigen::Quaterniond(matrix.linear());
    return std::make_pair(position, rotation);
}

//! Get joint state message for a single robot based on provided joint angles.
sensor_msgs::JointState M2A::DualArm::getSingleJointStateMessage(
    const std::string& robotName, const Eigen::Matrix<double, 7, 1>& q, double gripperWidth)
{
    sensor_msgs::JointState jointStateMessage;
    std::vector<double> jointAngles = eigen2stdVector(q);
    jointAngles.insert(jointAngles.end(), 2, gripperWidth / 2.0);
    jointStateMessage.position = jointAngles;
    jointStateMessage.name = { robotName + "_joint1", robotName + "_joint2", robotName + "_joint3",
        robotName + "_joint4", robotName + "_joint5", robotName + "_joint6", robotName + "_joint7",
        robotName + "_finger_joint1", robotName + "_finger_joint2" };
    // Stamp this message with the actual time. The time is required so that the robot_state_publishers, that subscribe
    // to the JointState message, can compute the /tf.
    jointStateMessage.header.stamp = ros::Time::now();
    return jointStateMessage;
}

//! Get joint state message for a dual robot based on provided joint angles.
sensor_msgs::JointState M2A::DualArm::getDualJointStateMessage(const std::array<std::string, NUM_OF_ROBOTS>& robotNames,
    const std::array<Eigen::Matrix<double, 7, 1>, NUM_OF_ROBOTS>& configs,
    const std::array<double, NUM_OF_ROBOTS>& gripperWidths)
{
    sensor_msgs::JointState jointStateMessage;
    jointStateMessage.position.clear();
    for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
        std::vector<double> q = eigen2stdVector(configs.at(ii));
        jointStateMessage.position.insert(jointStateMessage.position.end(), q.begin(), q.end());
        jointStateMessage.position.insert(jointStateMessage.position.end(), 2, gripperWidths.at(ii) / 2.0);
    }
    jointStateMessage.name.clear();
    for (size_t ii = 0; ii < NUM_OF_ROBOTS; ++ii) {
        std::vector<std::string> jointNames = { robotNames.at(ii) + "_joint1", robotNames.at(ii) + "_joint2",
            robotNames.at(ii) + "_joint3", robotNames.at(ii) + "_joint4", robotNames.at(ii) + "_joint5",
            robotNames.at(ii) + "_joint6", robotNames.at(ii) + "_joint7", robotNames.at(ii) + "_finger_joint1",
            robotNames.at(ii) + "_finger_joint2" };
        jointStateMessage.name.insert(jointStateMessage.name.end(), jointNames.begin(), jointNames.end());
    }
    return jointStateMessage;
}

//! Transforms poses for the TCP w.r.t. the base into poses of the panda_link8, i.e. flange, w.r.t. the base.
Eigen::Isometry3d M2A::DualArm::tcpToFlangeTransform(const Eigen::Isometry3d& tcpPose)
{
    // Constant transformation between TCP and flange. W.r.t. flange, the TCP is shifted to positive z-direction.
    // The TCP frame (which is defined by us) is rotated by -45 degrees around z-axis w.r.t. the flange.
    Eigen::Isometry3d tcpInFlange
        = posRot2mat((Eigen::Matrix<double, 3, 1>() << 0.0, 0.0, PlannerConfig::get().m_distanceFlangeToTCP).finished(),
            Eigen::Quaterniond(0.924, 0.0, 0.0, -0.383));
    return tcpPose * tcpInFlange.inverse();
}

//! Transforms poses w.r.t. the world into poses w.r.t. the robot base.
Eigen::Isometry3d M2A::DualArm::worldToBaseTransform(const Robot& robot, const Eigen::Isometry3d& poseInWorld)
{
    return PlannerConfig::get().m_baseInWorldTransform.at(robot).inverse() * poseInWorld;
}

//! Helper function to print the collision information after the collision check to the console.
void M2A::DualArm::printCollisionInfo(const collision_detection::CollisionResult& result)
{
    // typedef of ContactMap: std::map<std::pair<std::string, std::string>, std::vector<Contact> >
    ROS_WARN("Collision Information:");
    ROS_WARN_STREAM("Collision Flag: " << result.collision);
    for (auto const& contact : result.contacts) {
        ROS_WARN_STREAM("For " << contact.first.first << " and " << contact.first.second
                               << " the following bodies were in contact: ");
        for (auto const& bodyPair : contact.second) {
            ROS_WARN_STREAM("Body " << bodyPair.body_name_1 << " and " << bodyPair.body_name_2);
        }
    }
    ROS_WARN_STREAM("The overall closest distance is " << result.distance << ".");
}

//! Helper function to print the distance information after the distance calculation to the console.
void M2A::DualArm::printDistanceInfo(
    const collision_detection::DistanceRequest& request, const collision_detection::DistanceResult& result)
{
    std::cout << "-----------------------------------------------------------------" << std::endl;
    std::cout << "---------------------------- Request ----------------------------" << std::endl;
    std::cout << "-----------------------------------------------------------------" << std::endl;
    // Print the used active collision matrix for the request.
    std::cout << "Active Collision Matrix: " << std::endl;
    request.acm->print(std::cout);
    // The active set of link model for which collision checks are performed.
    std::cout << "Set of the link models that are checked for collision: " << std::endl;
    if (request.active_components_only) {
        for (const auto* element : *(request.active_components_only)) {
            std::cout << "Link Model: " << element->getName() << " consists of the following shapes:" << std::endl;
            for (const auto& shape : element->getShapes()) {
                shape->print();
            }
        }
    }
    // Further information:
    std::cout << "Compute Gradient (bool): " << request.compute_gradient << std::endl;
    std::cout << "Distance Threshold (double) [Only calculate distances for objects within this threshold to each "
                 "other. If set, this can significantly reduce the number of queries. ]: "
              << request.distance_threshold << std::endl;
    std::cout << "Enable Signed Distance (bool): " << request.enable_signed_distance << std::endl;
    std::cout << "Group name (std::string): " << request.group_name << std::endl;
    std::cout << "Type (enum: GLOBAL, SINGLE, LIMITED, ALL): " << request.type << std::endl;
    std::cout << "-----------------------------------------------------------------" << std::endl;
    std::cout << "---------------------------- Result  ----------------------------" << std::endl;
    std::cout << "-----------------------------------------------------------------" << std::endl;
    std::cout << "Collision (bool): " << result.collision << std::endl;
    std::cout << "----------------------- Minimum Distance Pair -----------------------------------" << std::endl;
    std::cout << "Body types are (enum: ROBOT_LINK, ROBOT_ATTACHED, WORLD_OBJECT) : "
              << result.minimum_distance.body_types[0] << " and " << result.minimum_distance.body_types[1] << std::endl;
    std::cout << "The Distance between the two bodies (double): " << result.minimum_distance.distance << std::endl;
    std::cout << "Link Names: " << result.minimum_distance.link_names[0] << " and "
              << result.minimum_distance.link_names[1] << std::endl;
    std::cout << "Normalized vector connecting closest points: " << result.minimum_distance.normal << std::endl;
    std::cout << "The two nearest point on the bodies: " << result.minimum_distance.nearest_points[0] << " and "
              << result.minimum_distance.nearest_points[1] << std::endl;
    std::cout << "----------------------- All Distance Pairs -----------------------------------" << std::endl;
    std::cout << "The DistanceMap has stored the following DistanceResultsData for the corresponding pairs: "
              << std::endl;
    for (const std::pair<std::pair<std::string, std::string>, std::vector<collision_detection::DistanceResultsData>>&
             element : result.distances) {
        std::cout << element.first.first << " vs. " << element.first.second << std::endl;
        for (auto const& value : element.second) {
            std::cout << "Body types are (enum: ROBOT_LINK, ROBOT_ATTACHED, WORLD_OBJECT) : " << value.body_types[0]
                      << " and " << value.body_types[1] << std::endl;
            std::cout << "The Distance between the two bodies (double): " << value.distance << std::endl;
            std::cout << "Link Names: " << value.link_names[0] << " and " << value.link_names[1] << std::endl;
            std::cout << "Normalized vector connecting closest points: " << value.normal << std::endl;
            std::cout << "The two nearest point on the bodies: " << value.nearest_points[0] << " and "
                      << value.nearest_points[1] << std::endl;
        }
    }
}

//! Compute the pseudo inverse of a matrix efficiently.
Eigen::MatrixXd M2A::DualArm::pseudoInverse(const Eigen::MatrixXd& a, double epsilon)
{
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(a, Eigen::ComputeThinU | Eigen::ComputeThinV);
    double tolerance = epsilon * std::max(a.cols(), a.rows()) * svd.singularValues().array().abs()(0);
    return svd.matrixV()
        * (svd.singularValues().array().abs() > tolerance)
              .select(svd.singularValues().array().inverse(), 0)
              .matrix()
              .asDiagonal()
        * svd.matrixU().adjoint();
}
