#pragma once

MOTION_CONTROLLER_TEMPLATE
MOTION_CONTROLLER::MotionController(MOTOR_LINK motors, MovementParameters default_movement_parameters) :
    motors(motors),
    default_movement_parameters(default_movement_parameters)
{}
