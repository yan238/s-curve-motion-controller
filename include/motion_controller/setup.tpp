#pragma once

template<typename MotorLinkType, std::size_t Size>
MotionController<MotorLinkType, Size>::MotionController(std::array<MotorLink<MotorLinkType>, Size> motor_links, MovementParameters default_movement_parameters) :
    motor_links(motor_links),
    default_movement_parameters(default_movement_parameters)
{}
