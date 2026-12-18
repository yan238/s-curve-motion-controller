#pragma once

#include "../motor_link/motor_link.hpp"

#define MOTION_CONTROLLER_TEMPLATE template<typename MotorLinkType, std::size_t Size>
#define MOTION_CONTROLLER MotionController<MotorLinkType, Size>
#define MOTOR_LINK MotorLink<MotorLinkType, Size>

MOTION_CONTROLLER_TEMPLATE
class MotionController {

// private:
public:

    MOTOR_LINK motors;

    struct MovementParameters {
        float v_max;
        float a_max;
        float j;
    } default_movement_parameters;
    MovementParameters& dmp = default_movement_parameters;

    struct MotionTimings {
        float ramp;
        float const_accel;
        float cruise;
        float total;
    };

    static MotionTimings get_motion_timings(float target_dist, MovementParameters movement_parameters);

    struct Phase {
        float s0;
        float v0;
        float a0;
        float j;
        float start_time;
        float end_time;
    };
    using Phases = std::array<Phase, 7>;

    constexpr static std::array<int, 7> jerk_phases = {1, 0, -1, 0, -1, 0, 1};

    static float get_a_at_t_phase(Phase p, float t);
    static float get_v_at_t_phase(Phase p, float t);
    static float get_s_at_t_phase(Phase p, float t);

    static Phases get_phases(MovementParameters movement_parameters, MotionTimings motion_timings);

    static int get_phase(Phases ps, float t);

    static float get_a_at_t(Phases ps, float t);
    static float get_v_at_t(Phases ps, float t);
    static float get_s_at_t(Phases ps, float t);

    static float get_t_at_s(float s, float s0, float v0, float a0, float j);

public:
    MotionController(MOTOR_LINK motors, MovementParameters default_movement_parameters);

    void move(float target_distance, MovementParameters movement_parameters);

};

#include "setup.tpp"
#include "calculations.tpp"
#include "move.tpp"

#undef MOTION_CONTROLLER_TEMPLATE
#undef MOTION_CONTROLLER
#undef MOTOR_LINK
