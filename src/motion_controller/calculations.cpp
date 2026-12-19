#pragma once

#include "motion_controller.hpp"

#include <complex>

inline float sq(float x) {return x * x;}
inline float cb(float x) {return x * x * x;}
inline float qd(float x) {return x * x * x * x;}


void MotionController::set_motion_timings() {
    float
    target_dist = movement_parameters.target_dist,
    v_max = movement_parameters.v_max,
    a_max = movement_parameters.a_max,
    j = movement_parameters.j;

    float a_peak = std::min(a_max, std::sqrt(j * v_max));
    float ramp_time = a_peak / j;
    float const_accel_time = (v_max / a_peak) - ramp_time;
    float accel_dist = a_peak * (sq(ramp_time) + (1.5f * ramp_time * const_accel_time) + (sq(const_accel_time) * 0.5f));
    float required_dist = 2.f * accel_dist;

    if (target_dist >= required_dist) {

        motion_timings.ramp = ramp_time;
        motion_timings.const_accel = const_accel_time;
        motion_timings.cruise = (target_dist - required_dist) / v_max;

    } else if (v_max >= (sq(a_max) / j) and target_dist >= 2.f * cb(a_max) / sq(j)) {

        float v_peak = -(sq(a_max) / j) + std::sqrt((2.f * qd(a_max) / sq(j)) + (target_dist * a_max));

        motion_timings.ramp = a_max / j;
        motion_timings.const_accel = (v_peak / a_max) - ramp_time;
        motion_timings.cruise = 0.f;

    } else {

        motion_timings.ramp = std::cbrt(target_dist / (2.f * j));
        motion_timings.const_accel = 0.f;
        motion_timings.cruise = 0.f;

    }

    motion_timings.total = (4 * motion_timings.ramp) + (2 * motion_timings.const_accel) + motion_timings.cruise;
}

void MotionController::set_phases() {
    phases[0] = {0, 0, 0, jerk_phases[0] * movement_parameters.j, 0};

    for (int i = 1; i < 7; ++i) {
        Phase& phase = phases[i];
        Phase& last_phase = phases[i - 1];

        phase.start_time = last_phase.start_time + time_phases[i - 1];
        last_phase.end_time = phase.start_time;

        phase.s0 = get_s_at_t_phase(i - 1, phase.start_time);
        phase.v0 = get_v_at_t_phase(i - 1, phase.start_time);
        phase.a0 = get_a_at_t_phase(i - 1, phase.start_time);
        phase.j = jerk_phases[i] * movement_parameters.j;

        last_phase.end_s = phase.s0;
    }
    phases[6].end_time = motion_timings.total;
    phases[6].end_s = movement_parameters.target_dist;
}

float MotionController::get_a_at_t_phase(int i, float t) {
    const Phase& p = phases[i];
    t = t - p.start_time;
    return p.a0 + (p.j * t);
}

float MotionController::get_v_at_t_phase(int i, float t) {
    const Phase& p = phases[i];
    t = t - p.start_time;
    return p.v0 + (p.a0 * t) + (p.j * sq(t) * 0.5f);
}

float MotionController::get_s_at_t_phase(int i, float t) {
    const Phase& p = phases[i];
    t = t - p.start_time;
    return p.s0 + (p.v0 * t) + (p.a0 * sq(t) * 0.5f) + (p.j * cb(t) * (1.f / 6.f));
}

int MotionController::get_phase_at_t(float t) {
    for (int i = 0; i < 7; ++i) {
        if (t < phases[i].end_time) {
            return i;
        }
    }
    return -1;
}

int MotionController::get_phase_at_s(float s) {
    for (int i = 0; i < 7; ++i) {
        if (s < phases[i].end_s) {
            return i;
        }
    }
    return -1;
}

float MotionController::get_a_at_t(float t) {
    return get_a_at_t_phase(get_phase_at_t(t), t);
}

float MotionController::get_v_at_t(float t) {
    return get_v_at_t_phase(get_phase_at_t(t), t);
}

float MotionController::get_s_at_t(float t) {
    return get_s_at_t_phase(get_phase_at_t(t), t);
}

float MotionController::get_t_at_s(float s) {

}
