#pragma once

#include <complex>

inline float sq(float x) {return x * x;}
inline float cb(float x) {return x * x * x;}
inline float qd(float x) {return x * x * x * x;}

template<typename MotorLinkType, std::size_t Size>
typename MotionController<MotorLinkType, Size>::MotionTimings MotionController<MotorLinkType, Size>::get_motion_timings(float target_dist, MovementParameters movement_parameters) {
    MotionTimings motion_timings;

    float
    v_max = movement_parameters.v_max,
    a_max = movement_parameters.a_max,
    j = movement_parameters.j;

    float a_peak = std::min(a_max, std::sqrt(j * v_max));
    float ramp_time = a_peak / j;
    float const_accel_time = (v_max / a_peak) - ramp_time;
    float accel_dist = a_peak * (sq(ramp_time) + (1.5f * ramp_time * const_accel_time) + (sq(const_accel_time) * 0.5));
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

    return motion_timings;
}

template<typename MotorLinkType, std::size_t Size>
float MotionController<MotorLinkType, Size>::get_v_at_t(Phase p, float t) {
    return p.v0 + (p.a0 * t) + (p.j * sq(t) * 0.5);
}

template<typename MotorLinkType, std::size_t Size>
float MotionController<MotorLinkType, Size>::get_s_at_t(Phase p, float t) {
    return p.s0 + (p.v0 * t) + (p.a0 * sq(t) * 0.5) + (p.j * cb(t) * (1.f / 6.f));
}

template<typename MotorLinkType, std::size_t Size>
float MotionController<MotorLinkType, Size>::get_t_at_s(float s, float s0, float v0, float a0, float j) {

}
