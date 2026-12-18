#pragma once

#include <complex>

inline float sq(float x) {return x * x;}
inline float cb(float x) {return x * x * x;}
inline float qd(float x) {return x * x * x * x;}

MOTION_CONTROLLER_TEMPLATE
typename MOTION_CONTROLLER::MotionTimings MOTION_CONTROLLER::get_motion_timings(float target_dist, MovementParameters movement_parameters) {
    MotionTimings motion_timings;

    float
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
    return motion_timings;
}

MOTION_CONTROLLER_TEMPLATE
std::array<typename MOTION_CONTROLLER::Phase, 7> MOTION_CONTROLLER::get_phases(MovementParameters movement_parameters, MotionTimings motion_timings) {
    std::array<float, 7> time_phases = {motion_timings.ramp, motion_timings.const_accel, motion_timings.ramp, motion_timings.cruise, motion_timings.ramp, motion_timings.const_accel, motion_timings.ramp};
    Phases phases = {{0, 0, 0, jerk_phases[0] * movement_parameters.j, 0}};

    for (int i = 1; i < 7; ++i) {
        Phase& last_phase = phases[i - 1];
        phases[i].start_time = last_phase.start_time + time_phases[i - 1];
        last_phase.end_time = phases[i].start_time;

        phases[i].s0 = get_s_at_t_phase(last_phase, phases[i].start_time);
        phases[i].v0 = get_v_at_t_phase(last_phase, phases[i].start_time);
        phases[i].a0 = get_a_at_t_phase(last_phase, phases[i].start_time);
        phases[i].j = jerk_phases[i] * movement_parameters.j;
    }
    phases[6].end_time = motion_timings.total;

    return phases;
}

MOTION_CONTROLLER_TEMPLATE
float MOTION_CONTROLLER::get_a_at_t_phase(Phase p, float t) {
    t = t - p.start_time;
    return p.a0 + (p.j * t);
}

MOTION_CONTROLLER_TEMPLATE
float MOTION_CONTROLLER::get_v_at_t_phase(Phase p, float t) {
    t = t - p.start_time;
    return p.v0 + (p.a0 * t) + (p.j * sq(t) * 0.5);
}

MOTION_CONTROLLER_TEMPLATE
float MOTION_CONTROLLER::get_s_at_t_phase(Phase p, float t) {
    t = t - p.start_time;
    return p.s0 + (p.v0 * t) + (p.a0 * sq(t) * 0.5) + (p.j * cb(t) * (1.f / 6.f));
}

MOTION_CONTROLLER_TEMPLATE
int MOTION_CONTROLLER::get_phase(Phases ps, float t) {
    for (int i = 0; i < 7; ++i) {
        if (t < ps[i].end_time) {
            return i;
        }
    }
    return 7;
}

MOTION_CONTROLLER_TEMPLATE
float MOTION_CONTROLLER::get_a_at_t(Phases ps, float t) {
    return get_a_at_t_phase(ps[get_phase(ps, t)], t);
}

MOTION_CONTROLLER_TEMPLATE
float MOTION_CONTROLLER::get_v_at_t(Phases ps, float t) {
    return get_v_at_t_phase(ps[get_phase(ps, t)], t);
}

MOTION_CONTROLLER_TEMPLATE
float MOTION_CONTROLLER::get_s_at_t(Phases ps, float t) {
    return get_s_at_t_phase(ps[get_phase(ps, t)], t);
}

MOTION_CONTROLLER_TEMPLATE
float MOTION_CONTROLLER::get_t_at_s(float s, float s0, float v0, float a0, float j) {

}
