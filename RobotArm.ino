// RobotArm.ino
#include "RobotArm.h"

// Create an instance of the RobotArm library
RobotArm arm(0x40); // PCA9685 I2C address is 0x40

void setup() {
    arm.begin(); // Initialize the robot arm
}

void loop() {
    arm.update(); // Update joystick readings and servo positions
    // Add any other logic here if needed for specific tests or behaviors
}