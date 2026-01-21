// RobotArm.h
#ifndef ROBOTARM_H
#define ROBOTARM_H

#include <Arduino.h>
#include <Wire.h>

// Enums from PCA9685
enum PCA9685_OutputDriverMode {
    PCA9685_OutputDriverMode_OpenDrain = 0,
    PCA9685_OutputDriverMode_TotemPole = 1,
    PCA9685_OutputDriverMode_Undefined = -1,
    PCA9685_OutputDriverMode_Count = 2
};

enum PCA9685_OutputEnabledMode {
    PCA9685_OutputEnabledMode_Normal = 0,
    PCA9685_OutputEnabledMode_Inverted = 1,
    PCA9685_OutputEnabledMode_Undefined = -1,
    PCA9685_OutputEnabledMode_Count = 2
};

enum PCA9685_OutputDisabledMode {
    PCA9685_OutputDisabledMode_Low = 0,
    PCA9685_OutputDisabledMode_High = 1,
    PCA9685_OutputDisabledMode_Floating = 2,
    PCA9685_OutputDisabledMode_Undefined = -1,
    PCA9685_OutputDisabledMode_Count = 3
};

enum PCA9685_ChannelUpdateMode {
    PCA9685_ChannelUpdateMode_AfterStop = 0,
    PCA9685_ChannelUpdateMode_AfterAck = 1,
    PCA9685_ChannelUpdateMode_Undefined = -1,
    PCA9685_ChannelUpdateMode_Count = 2
};

enum PCA9685_PhaseBalancer {
    PCA9685_PhaseBalancer_None = 0,
    PCA9685_PhaseBalancer_Linear = 1,
    PCA9685_PhaseBalancer_Undefined = -1,
    PCA9685_PhaseBalancer_Count = 2
};

// Forward declaration
class PCA9685_ServoEval;

class PCA9685 {
public:
    static void resetDevices();

    // Constructor - pass an I2C address, and an optional TwoWire instance and speed.
    // Default to Wire and 400kHz.
    PCA9685(byte i2cAddress = 0x40, TwoWire& i2cWire = Wire, uint32_t i2cSpeed = 400000);

    void init(PCA9685_OutputDriverMode driverMode = PCA9685_OutputDriverMode_TotemPole,
              PCA9685_OutputEnabledMode enabledMode = PCA9685_OutputEnabledMode_Normal,
              PCA9685_OutputDisabledMode disabledMode = PCA9685_OutputDisabledMode_Floating,
              PCA9685_ChannelUpdateMode updateMode = PCA9685_ChannelUpdateMode_AfterStop,
              PCA9685_PhaseBalancer phaseBalancer = PCA9685_PhaseBalancer_None);

    void setPWMFrequency(float pwmFrequency);
    void setPWMFreqServo();
    void setChannelPWM(int channel, uint16_t pwmAmount);

protected:
    byte getMode2Value();
    void getPhaseCycle(int channel, uint16_t pwmAmount, uint16_t *phaseBegin, uint16_t *phaseEnd);
    void writeChannelBegin(int channel);
    void writeChannelPWM(uint16_t phaseBegin, uint16_t phaseEnd);
    void writeChannelEnd();
    void writeRegister(byte regAddress, byte value);
    byte readRegister(byte regAddress);
    void i2cWire_begin();
    void i2cWire_beginTransmission(uint8_t addr);
    uint8_t i2cWire_endTransmission(void);
    uint8_t i2cWire_requestFrom(uint8_t addr, uint8_t len);
    size_t i2cWire_write(uint8_t data);
    uint8_t i2cWire_read(void);

    byte _i2cAddress;
    TwoWire* _i2cWire;
    uint32_t _i2cSpeed;
    PCA9685_OutputDriverMode _driverMode;
    PCA9685_OutputEnabledMode _enabledMode;
    PCA9685_OutputDisabledMode _disabledMode;
    PCA9685_ChannelUpdateMode _updateMode;
    PCA9685_PhaseBalancer _phaseBalancer;
    bool _isProxyAddresser; 
    byte _lastI2CError;     
};

class PCA9685_ServoEval {
public:
    PCA9685_ServoEval(uint16_t minPWMAmount = 123, uint16_t maxPWMAmount = 492);
    ~PCA9685_ServoEval();

    uint16_t pwmForAngle(float angle);

protected:
    float *_coeff;
    bool _isCSpline; 
};

class ServoMotor {
public:
    ServoMotor(PCA9685& pca, int channel, uint16_t minPWMAmount = 123, uint16_t maxPWMAmount = 492);
    void setPosition(int angle);
    void release(); 

private:
    PCA9685& _pca;
    int _channel;
    PCA9685_ServoEval _servoEval;
};

// Main RobotArm control class
class RobotArm {
public:
    RobotArm(uint8_t i2cAddress = 0x40);

    void begin();
    void update();

    // High-level control functions for Scratch-like block coding
    void setRightArmAngle(int angle);
    void setBaseRotateAngle(int angle);
    void setClawAngle(int angle);
    void setLeftArmAngle(int angle);
    void moveRightArm(int direction); // direction: 1 for increase, -1 for decrease
    void moveBase(int direction);     // direction: 1 for increase, -1 for decrease
    void moveLeftArm(int direction);  // direction: 1 for increase, -1 for decrease
    void openClaw();
    void closeClaw();

private:
    PCA9685 _pca;
    ServoMotor _s1, _s2, _s3, _s4;

    // Joystick pin definitions (kept private as they are managed internally)
    const int JOY_LEFT_Y_PIN = 36;
    const int JOY_LEFT_X_PIN = 32;
    const int JOY_RIGHT_Y_PIN = 33;
    const int JOY_RIGHT_B_PIN = 18; // Digital input for button

    // Power supply pins for the right joystick module
    const int POWER_JOY_RIGHT_VCC_PIN = 27;
    const int POWER_JOY_RIGHT_GND_PIN = 15;

    // Global variables for servo positions
    int _num1_rightArm = 60;
    int _num2_baseRotate = 90;
    int _num4_leftArm = 130;

    // Joystick readings
    int _Left_Y_val = 0;
    int _Left_X_val = 0;
    int _Right_Y_val = 0;
    bool _Right_B_val = false;

    // Helper functions for joystick control (private to the RobotArm class)
    void _readJoystickValues();
    void _baseplate_rotate_logic();
    void _clamp_claw_logic();
    void _left_arm_logic();
    void _right_arm_logic();
};

#endif // ROBOTARM_H