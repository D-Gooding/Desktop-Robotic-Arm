#pragma once

#include "types.hpp"
#include "robot_config.hpp"

#include <optional>

namespace robot {

class Kinematics {
public:

    explicit Kinematics(const RobotConfig& config);

    std::optional<JointAngles> inverse(
        const Position& target,
        double tool_pitch
    ) const;

private:

    RobotConfig config_;
};

}