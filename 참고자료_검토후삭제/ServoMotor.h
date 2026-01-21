// ServoMotor.h
#ifndef _SERVOMOTOR_H
#define _SERVOMOTOR_H

#include "PCA9685.h"

class ServoMotor {
public:
    ServoMotor(PCA9685& pca, int channel, uint16_t minPWMAmount = 122, uint16_t maxPWMAmount = 491);
    void setPosition(int angle);
    void release();

private:
    PCA9685& _pca;
    int _channel;
    PCA9685_ServoEval _servoEval;
};

#endif // _SERVOMOTOR_H