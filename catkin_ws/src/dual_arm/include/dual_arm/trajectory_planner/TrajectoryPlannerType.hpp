/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

namespace M2A::DualArm {
//! Different trajectory planner types are used by the motion planning module.
/*!
 * There are different available trajectory planners that can be used to run in different threads.
 * The different configured planners are stored in the MotionPlannerConfig::m_trajectoryPlanner variable. Look up the
 * details within the different trajectory planners.
 */
enum class TrajectoryPlannerType {
    NONE, // Error case.
    CUBIC_SPLINE_DJS, // SplinePlannerDJS.hpp
    QUINTIC_SPLINE_DJS, // SplinePlannerDJS.hpp
    CUBIC_SPLINE_CJS, // SplinePlannerCJS.hpp
    QUINTIC_SPLINE_CJS, // SplinePlannerCJS.hpp
    CUBIC_SPLINE_DTS, // SplinePlannerDTS.hpp
    QUINTIC_SPLINE_DTS // SplinePlannerDTS.hpp
};
} // namespace M2A::DualArm
