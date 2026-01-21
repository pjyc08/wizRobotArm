// ServoMotor.cpp
#include "ServoMotor.h"

ServoMotor::ServoMotor(PCA9685& pca, int channel, uint16_t minPWMAmount, uint16_t maxPWMAmount)
    : _pca(pca), _channel(channel), _servoEval(minPWMAmount, maxPWMAmount) {
    // PCA9685 will be initialized in main setup
}

void ServoMotor::setPosition(int angle) {
    uint16_t pwmValue = _servoEval.pwmForAngle(angle);
    _pca.setChannelPWM(_channel, pwmValue);
}

void ServoMotor::release() {
    _pca.setChannelPWM(_channel, 0);
}