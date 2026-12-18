#pragma once

#include <functional>

template <typename T, std::size_t N>
class MotorController {

private:

    std::array<std::reference_wrapper<T>, N> instances;

    using RunFunc = void (T::*)(int);
    RunFunc run_func;

    using ResetEncoderFunc = void (T::*)();
    ResetEncoderFunc reset_encoder_func;

    using GetEncoderCountFunc = int (T::*)();
    GetEncoderCountFunc get_encoder_count_func;

    using BrakeFunc = void (T::*)();
    BrakeFunc brake_func;

public:

    MotorController(std::array<std::reference_wrapper<T>, N> instances, RunFunc run_func, GetEncoderCountFunc get_encoder_count_func, ResetEncoderFunc reset_encoder_func, BrakeFunc brake_func) : instances(instances), run_func(run_func), reset_encoder_func(reset_encoder_func), get_encoder_count_func(get_encoder_count_func), brake_func(brake_func) {}

    void run(int i, int power) {
        std::invoke(run_func, instances[i].get(), power);
    }

    int get_encoder_count(int i) {
        return std::invoke(get_encoder_count_func, instances[i].get());
    }

    void reset_encoder_count(int i) {
        std::invoke(reset_encoder_func, instances[i].get());
    }

    void brake(int i) {
        std::invoke(brake_func, instances[i].get());
    }

};
