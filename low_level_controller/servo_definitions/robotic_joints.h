#pragma once

#include <stdint.h>

enum class RobotJoint : uint8_t{
    BASE = 0,
    SHOULDER,
    ELBOW,
    WRIST,
    HAND,
    COUNT
};

enum class ServoType : uint8_t{
    MG996R, //Medium servo
    DS3225, //Large 25kg servo
    SG90    //9g small servo
};

struct ServoConfig {
    ServoType type;
    uint8_t channel;
    uint16_t minPulse;
    uint16_t maxPulse;
    uint16_t minAngle;
    uint16_t maxAngle;
};

inline constexpr ServoConfig servoTable[] = {
    {ServoType::MG996R,0,600,2900,0,180},
    {ServoType::DS3225,1,600,2870,0,180},
    {ServoType::MG996R,2,600,2900,0,180},
    {ServoType::MG996R,3,600,2900,0,180},
    {ServoType::SG90,4,700,3000,0,180}

};

constexpr uint8_t SERVO_COUNT = static_cast<uint8_t>(RobotJoint::COUNT);

constexpr const ServoConfig& getServoConfig(RobotJoint joint) {
    return servoTable[static_cast<uint8_t>(joint)];
}



