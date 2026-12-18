#pragma once

#include "motion_controller.hpp"

void MotionController::move(float target_distance, MovementParameters movement_parameters) {
    MotionTimings motion_timings = get_motion_timings(target_distance, movement_parameters);
    Phases phases = get_phases(movement_parameters, motion_timings);
}
