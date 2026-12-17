#pragma once

#include <functional>

template <typename T>
class MotorLink {

private:

    T& instance;

    using RunFunc = void (T::*)(int);
    RunFunc run_func;

    using ResetEncoderFunc = void (T::*)();
    ResetEncoderFunc reset_encoder_func;

    using GetEncoderCountFunc = int (T::*)();
    GetEncoderCountFunc get_encoder_count_func;

    using BrakeFunc = void (T::*)();
    BrakeFunc brake_func;

public:

    MotorLink(T& instance, RunFunc run_func, GetEncoderCountFunc get_encoder_count_func, ResetEncoderFunc reset_encoder_func, BrakeFunc brake_func) : instance(instance), run_func(run_func), get_encoder_count_func(get_encoder_count_func), reset_encoder_func(reset_encoder_func), brake_func(brake_func) {}

    void run(int power) {
        std::invoke(run_func, instance, power);
    }

    int get_encoder_count() {
        return std::invoke(get_encoder_count_func, instance);
    }

    void reset_encoder() {
        std::invoke(reset_encoder_func, instance);
    }

    void brake() {
        std::invoke(brake_func, instance);
    }

};
