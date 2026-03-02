/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

namespace M2A::DualArm {
//! Different path planner types are used by the motion planning module.
/*!
 * There are different available path planners that can be used to run in different threads.
 * The different configured planners are stored in the MotionPlannerConfig::m_pathPlanner variable. Look up the
 * details within the different path planners.
 */
enum class PathPlannerType {
    NONE, // Error case.
    PTP_PLANNER_DJS, // PathPlannerDJS.hpp with PtpPlannerJS.hpp
    MOVEIT_PLANNER_DJS, // PathPlannerDJS.hpp with MoveItPlannerJS.hpp
    MOVEIT_PLANNER_CJS, // PathPlannerCJS.hpp with MoveItPlannerJS.hpp
    PTP_PLANNER_DTS, // PtpPlannerDTS.hpp
    RRT_DJS, // PathPlannerDJS.hpp with OMPLPlannerJS.hpp
    RRTstar_DJS, // PathPlannerDJS.hpp with OMPLPlannerJS.hpp
    PTP_PLANNER_CJS, // PathPlannerCJS.hpp with PtpPlannerJS.hpp
    RRT_CJS, // PathPlannerCJS.hpp with OMPLPlannerJS.hpp
    RRTstar_CJS, // PathPlannerCJS.hpp with OMPLPlannerJS.hpp
    RRTconnect_DJS, // PathPlannerDJS.hpp with OMPLPlannerJS.hpp
    RRTconnect_CJS, // PathPlannerCJS.hpp with OMPLPlannerJS.hpp
};
} // namespace M2A::DualArm
