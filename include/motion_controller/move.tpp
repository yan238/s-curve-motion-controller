#pragma once

template <typename MotorLinkType, std::size_t Size>
void MotionController<MotorLinkType, Size>::move(float target_distance, std::optional<MovementParameters> movement_parameters) {
    MotionTimings motion_timings = get_motion_timings(target_distance, movement_parameters);

    
}
