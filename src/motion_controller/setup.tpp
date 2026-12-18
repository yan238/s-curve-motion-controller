#pragma once

template<typename MotorLinkType, std::size_t Size>
MotionController<MotorLinkType, Size>::MotionController(MotorLink<MotorLinkType, Size> motors, MovementParameters default_movement_parameters) :
    motors(motors),
    default_movement_parameters(default_movement_parameters)
{}
