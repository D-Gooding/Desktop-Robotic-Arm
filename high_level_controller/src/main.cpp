#include "robot/kinematics.hpp"

#include <iostream>

int main() {

    robot::RobotConfig config {
        .L1 = 100.0,
        .L2 = 150.0,
        .L3 = 120.0,
        .L4 = 50.0
    };

    robot::Kinematics ik(config);

    robot::Position target {
        .x = 150.0,
        .y = 100.0,
        .z = 200.0
    };

    auto result = ik.inverse(target, -1.57079632679);

    if (!result) {
        std::cout << "Target unreachable\n";
        return 1;
    }

    std::cout << "Base: " << result->base << '\n';
    std::cout << "Shoulder: " << result->shoulder << '\n';
    std::cout << "Elbow: " << result->elbow << '\n';
    std::cout << "Wrist: " << result->wrist << '\n';
}