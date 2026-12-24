#pragma once

namespace robot {

struct Position {
    double x;
    double y;
    double z;
};

struct JointAngles {
    double base;
    double shoulder;
    double elbow;
    double wrist;
};

}