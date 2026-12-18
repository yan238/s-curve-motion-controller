#pragma once

#include "motion_controller.hpp"

MotionController::MotionController(MovementParameters movement_parameters) : movement_parameters(movement_parameters) {
    set_motion_timings();
    set_phases();
}
