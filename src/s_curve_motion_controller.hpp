#pragma once

#if __cplusplus < 201703L
    #error "The s-curve-motion-controller library requires C++17 or later. (yes it is possible to upgrade the version)"
#endif
#include "motion_controller/motion_controller.hpp"

template <typename MotorType, std::size_t MotorCount>
class SCurveMotionController {
private:

    MotorController<MotorType, MotorCount> motors;

    MotionController::MovementParameters default_movement_parameters;
    MotionController::MovementParameters& dmp = default_movement_parameters;

};
