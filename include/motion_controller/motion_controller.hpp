#pragma once

#include "../motor_link.hpp"

#include <optional>

template <typename MotorLinkType, std::size_t Size>
class MotionController {

// private:
public:

    std::array<MotorLink<MotorLinkType>, Size> motor_links;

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
    };

    static MotionTimings get_motion_timings(float target_dist, MovementParameters movement_parameters);

    struct Phase {
        float s0;
        float v0;
        float a0;
        float j;
        float duration;
    };

    static float get_v_at_t(Phase p, float t);
    static float get_s_at_t(Phase p, float t);

    static std::array<Phase, 7> get_phases(MovementParameters movement_parameters, MotionTimings motion_timings);

    static float get_t_at_s(float s, float s0, float v0, float a0, float j);

public:
    MotionController(std::array<MotorLink<MotorLinkType>, Size> motor_links, MovementParameters default_movement_parameters);

    void move(float target_distance, std::optional<MovementParameters> movement_parameters = std::nullopt);

};

#include "setup.tpp"
#include "calculations.tpp"
#include "move.tpp"
