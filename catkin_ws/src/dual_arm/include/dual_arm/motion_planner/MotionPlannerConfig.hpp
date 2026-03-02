/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

#include "dual_arm/controller/MotionControllerType.hpp"
#include "dual_arm/path_planner/PathPlannerType.hpp"
#include "dual_arm/trajectory_planner/TrajectoryPlannerType.hpp"
#include <string>
#include <vector>

namespace M2A::DualArm {
//! Struct containing all necessary information for setting up a single MotionPlanner.
/*!
 * A MotionPlanner consists of a path planner, a path post-processor, a trajectory planner and a motion controller.
 * Make sure that the individual configuration of a motion planner is reasonable, e.g. do not combine a task space path
 * planner with a joint space trajectory planner.
 */
struct MotionPlannerConfig {
    std::string m_name{ "none" };
    PathPlannerType m_pathPlanner{ PathPlannerType::NONE };
    TrajectoryPlannerType m_trajectoryPlanner{ TrajectoryPlannerType::NONE };
    MotionControllerType m_motionController{ MotionControllerType::NONE };
};
} // namespace M2A::DualArm
