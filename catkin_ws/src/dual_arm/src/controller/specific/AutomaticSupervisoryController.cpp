/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "dual_arm/controller/specific/AutomaticSupervisoryController.hpp"
#include "dual_arm/context/container/LoggingDataContainer.hpp"
#include "dual_arm/utils/utility_functions.hpp"
#include <stdexcept>
#include <tuple>

//! Overloaded () operator to evaluate the underlying trajectory on the real robot.
std::variant<franka::JointVelocities, franka::Torques> M2A::DualArm::AutomaticSupervisoryController::operator()(
    const Robot& robot, const franka::RobotState& robotState, franka::Duration period)
{
    if (!m_trajectory) {
        throw std::runtime_error(
            "AutomaticSupervisoryController.cpp: Trajectory needs to be set before evaluating it!");
    }
    m_evaluationTimes.at(robot) += period.toSec();
    auto referenceSignals = m_trajectory->evaluate(robot, m_evaluationTimes.at(robot));
    franka::JointVelocities output(eigen2stdArray(Eigen::Matrix<double, 7, 1>::Zero()));
    if (!referenceSignals.has_value()) {
        output.motion_finished = true;
        return output;
    }
    // Compute ASC.
    auto [pose, vel, acc] = referenceSignals.value();
    Eigen::Matrix<double, 7, 1> qDot = computeASC(robot, pose, vel);
    // Log the robot state and commanded values.
    getContextManagerNonConst()->setRobotState(
        robot, robotState, getContextManager()->getContext().getRobotModelContainer().getFrankaModel());
    // Command output.
    output.dq = eigen2stdArray(qDot);
    output.motion_finished = m_trajectory->isFinished(robot, m_evaluationTimes.at(robot));
    return output;
}

//! Overloaded () operator to evaluate the underlying trajectory during simulation.
std::tuple<Eigen::Matrix<double, 7, 1>, bool> M2A::DualArm::AutomaticSupervisoryController::operator()(
    const Robot& robot, const moveit::core::RobotState& robotState, double period)
{
    if (!m_trajectory) {
        throw std::runtime_error(
            "AutomaticSupervisoryController.cpp: Trajectory needs to be set before evaluating it!");
    }
    m_evaluationTimes.at(robot) += period;
    // Evaluated reference signals.
    auto referenceSignals = m_trajectory->evaluate(robot, m_evaluationTimes.at(robot));
    if (!referenceSignals.has_value()) {
        return { Eigen::Matrix<double, 7, 1>::Zero(), true };
    }
    auto [pose, vel, acc] = referenceSignals.value();
    Eigen::Matrix<double, 7, 1> qDot = computeASC(robot, pose, vel);
    // Log the robot state and the commanded values.
    getContextManagerNonConst()->setRobotState(robot, robotState,
        getContextManager()->getContext().getRobotModelContainer().getFrankaModel(),
        { Eigen::Matrix<double, 7, 1>::Zero(), qDot, Eigen::Matrix<double, 7, 1>::Zero(),
            Eigen::Matrix<double, 7, 1>::Zero() });
    return { qDot, m_trajectory->isFinished(robot, m_evaluationTimes.at(robot)) };
}

//! Setter for \ref m_trajectory.
bool M2A::DualArm::AutomaticSupervisoryController::setTrajectory(std::unique_ptr<Trajectory>&& trajectory)
{
    // Take ownership from the unique_ptr and down cast the pointer.
    auto* tmp = dynamic_cast<TrajectoryContTS*>(trajectory.release());
    // Check successful down cast.
    if (!tmp) {
        return false;
    }
    // Set the trajectory.
    m_trajectory = std::move(std::unique_ptr<TrajectoryContTS>(tmp));
    m_evaluationTimes = { 0.0, 0.0 };
    const double maxDuration
        = std::max(m_trajectory->getDuration(Robot::first), m_trajectory->getDuration(Robot::second));
    // Go through the trajectory for each robot and ignore collisions with the other robot.
    for (double time = 0.0; time < maxDuration; time += 0.05) {
        std::array<Eigen::Isometry3d, NUM_OF_ROBOTS> wRef;
        for (size_t robID = 0; robID < NUM_OF_ROBOTS; ++robID) {
            auto refSignal = m_trajectory->evaluate(static_cast<Robot>(robID), time);
            if (refSignal.has_value()) {
                std::tie(wRef.at(robID), std::ignore, std::ignore) = refSignal.value();
            } else {
                // Use current robot pose in case nothing was planned.
                wRef.at(robID) = posRot2mat(
                    getContextManager()->getContext().getRobotDataContainer().getWTrans(static_cast<Robot>(robID)),
                    getContextManager()->getContext().getRobotDataContainer().getWRot(static_cast<Robot>(robID)));
            }
        }
        if (!getContextManagerNonConst()->getContext().getEnvironmentModelContainer().isValid(
                wRef, getContextManagerNonConst()->getContext().getRobotModelContainer())) {
            ROS_ERROR("AutomaticSupervisoryController.hpp: The combination of the two trajectories is not valid.");
            // ToDo: Implement Coordination.
            return false;
        }
    }
    return true;
}

//! Computes the Automatic Supervisory Control on velocity level.
Eigen::Matrix<double, 7, 1> M2A::DualArm::AutomaticSupervisoryController::computeASC(
    const Robot& robot, const Eigen::Isometry3d& wDes, const Eigen::Matrix<double, 6, 1>& wDotDes)
{
    Eigen::MatrixXd q = getContextManager()->getContext().getRobotDataContainer().getQ(robot);
    Eigen::MatrixXd J = getContextManager()->getContext().getRobotDataContainer().getJFlange(robot); // NOLINT
    // ToDo: Calculate the secondary objectives.
    //    Eigen::Matrix<double, 7, 1> gradient = PlannerConfig::get().m_gainJla * jointLimitAvoidance(q).first
    //        + PlannerConfig::get().m_gainCmf * comfortPose(q).first
    //        + PlannerConfig::get().m_gainMnp * manipulability(J).first
    //        + PlannerConfig::get().m_gainCmp * compatibility(J, (Eigen::Vector3d() << 1.0, 1.0, 0.0).finished()).first
    //        + PlannerConfig::get().m_gainObstAvoi
    //            * obstacleAvoidance(q, getContextManager()->getContext().getEnvironmentModelContainer()).first;
    // Compute ASC.
    Eigen::MatrixXd Jpsd = pseudoInverse(J); // NOLINT
    return Jpsd * driftCompensation(robot, wDes, wDotDes);
    //- (Eigen::Matrix<double, 7, 7>::Identity() - Jpsd * J) * gradient;
}

//! Drift compensation.
Eigen::Matrix<double, 6, 1> M2A::DualArm::AutomaticSupervisoryController::driftCompensation(
    const Robot& robot, const Eigen::Isometry3d& wDes, const Eigen::Matrix<double, 6, 1>& wDotDes) const
{
    // Formulate the current orientation such that the motion between the current orientation and the desired
    // orientation is shortest.
    Eigen::Quaterniond currentOrientation = getContextManager()->getContext().getRobotDataContainer().getWRot(robot);
    Eigen::Quaterniond desiredOrientation(wDes.linear());
    if (desiredOrientation.dot(currentOrientation) < 0.0) {
        currentOrientation.coeffs() *= -1.0;
    }
    // Calculate the error/delta between the quaternions. This is equivalent to the formulation with rotation matrices:
    // ee_A_des = 0_A_ee.transpose() * 0_A_des // transpose() corresponds to inverse() for unit quaternions.
    Eigen::Quaterniond errorQuaternion = currentOrientation.inverse() * desiredOrientation;
    // Get the rotational axis of the angular velocity, i.e. errorQuaternion.vec(), in the world frame.
    Eigen::Vector3d errorRotationInWorldFrame
        = getContextManager()->getContext().getRobotDataContainer().getWRot(robot) * errorQuaternion.vec();
    // Compute effective task space velocities.
    Eigen::Matrix<double, 6, 1> effectiveTaskSpaceInput = Eigen::Matrix<double, 6, 1>::Zero();
    effectiveTaskSpaceInput.head(3) = PlannerConfig::get().m_gainDriftCompensation
            * (wDes.translation() - getContextManager()->getContext().getRobotDataContainer().getWTrans(robot))
        + wDotDes.head(3);
    effectiveTaskSpaceInput.tail(3)
        = PlannerConfig::get().m_gainDriftCompensation * errorRotationInWorldFrame + wDotDes.tail(3);
    return effectiveTaskSpaceInput;
}
