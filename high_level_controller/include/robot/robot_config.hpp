#pragma once

namespace robot {

struct RobotConfig {
    double L1; // Base to shoulder
    double L2; // Shoulder to elbow
    double L3; // Elbow to wrist
    double L4; // Wrist to gripper tip
};

}