#include "motion_controller.hpp"

MotionController::MotionController(MovementParameters movement_parameters, int cubic_solver_iterations) : movement_parameters(movement_parameters), cubic_solver_iterations(cubic_solver_iterations) {
    set_motion_timings();
    set_phases();
}
