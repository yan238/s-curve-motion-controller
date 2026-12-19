#pragma once

#include "../motor_controller/motor_controller.hpp"

class MotionController {

// private:
public:

    struct MovementParameters {
        float target_dist;
        float v_max;
        float a_max;
        float j;
    } movement_parameters;

    struct MotionTimings {
        float ramp;
        float const_accel;
        float cruise;
        float total;
    } motion_timings;
    std::array<std::reference_wrapper<float>, 7> time_phases = {motion_timings.ramp, motion_timings.const_accel, motion_timings.ramp, motion_timings.cruise, motion_timings.ramp, motion_timings.const_accel, motion_timings.ramp};

    void set_motion_timings();

    struct Phase {
        float start_s;
        float end_s;

        float start_v;
        float end_v;

        float start_a;

        float j;

        float start_time;
        float end_time;
    };

    constexpr static std::array<int, 7> jerk_phases = {1, 0, -1, 0, -1, 0, 1};

    float get_a_at_t_phase(int i, float t, bool use_local_t = false);
    float get_v_at_t_phase(int i, float t, bool use_local_t = false);
    float get_s_at_t_phase(int i, float t, bool use_local_t = false);

    std::array<Phase, 7> phases;
    void set_phases();

    int get_phase_at_t(float t);
    int get_phase_at_s(float s);

    float get_a_at_t(float t);
    float get_v_at_t(float t);
    float get_s_at_t(float t);

    int cubic_solver_iterations;
    float get_v_at_s(float s);

public:
    MotionController(MovementParameters movement_parameters, int cubic_solver_iterations);

};
