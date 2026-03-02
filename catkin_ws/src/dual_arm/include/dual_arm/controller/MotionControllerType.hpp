/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#pragma once

namespace M2A::DualArm {
//! Different motion controller types that are used by the motion planners.
/*!
 * There are different available motion controllers that can be used to run in different threads. The different
 * configured controllers are stored in the MotionPlannerConfig::m_motionController variable. Look up the
 * details within the different motion controllers.
 */
enum class MotionControllerType {
    NONE, // Error Case.
    SIMPLE_CONTROLLER_JS, // SimpleControllerJS.hpp
    COORDINATION_CONTROLLER_JS, // CoordinationControllerJS.hpp
    AUTOMATIC_SUPERVISORY_CONTROLLER // AutomaticSupervisoryController.hpp
};
} // namespace M2A::DualArm
