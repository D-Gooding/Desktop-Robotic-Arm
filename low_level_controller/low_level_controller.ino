#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <ArduinoJson.h>

#include "servo_definitions/robotic_joints.h"

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

void move_servo_to_angle(RobotJoint joint_enum, double angle){
  const ServoConfig& servo_data = getServoConfig(joint_enum);

  int pulseWidth = map(angle, servo_data.minAngle, servo_data.maxAngle, servo_data.minPulse, servo_data.maxPulse);
  pwm.writeMicroseconds(servo_data.channel, pulseWidth);

}




void setup() {
  Serial.begin(9600);

  pwm.begin();
  pwm.setPWMFreq(50);
  delay(30);
  move_servo_to_angle(RobotJoint::ELBOW,90);


}

void loop() {
  if(Serial.available() > 0){
    JsonDocument doc;

    DeserializationError error = deserializeJson(doc, Serial);

    // Test if parsing succeeds.
    if (error) {
      Serial.print(F("deserializeJson() failed: "));
      Serial.println(error.f_str());
      return;
    }

    int base_angle = doc["BASE"].as<int>();
    int shoulder_angle = doc["SHOULDER"].as<int>();
    int elbow_angle = doc["ELBOW"].as<int>();
    int wrist_angle = doc["WRIST"].as<int>();
    int hand_angle = doc["HAND"].as<int>();

    move_servo_to_angle(RobotJoint::BASE,base_angle);
    move_servo_to_angle(RobotJoint::SHOULDER,shoulder_angle);
    move_servo_to_angle(RobotJoint::ELBOW,elbow_angle);
    move_servo_to_angle(RobotJoint::WRIST,wrist_angle);
    move_servo_to_angle(RobotJoint::HAND,hand_angle);

    while (Serial.available()) {
      Serial.read();
    }
  }

}
