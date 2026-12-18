#pragma once

MOTION_CONTROLLER_TEMPLATE
void MOTION_CONTROLLER::move(float target_distance, MovementParameters movement_parameters) {
    MotionTimings motion_timings = get_motion_timings(target_distance, movement_parameters);
    std::array<Phase, 7> phases = get_phases(movement_parameters, motion_timings);
}
