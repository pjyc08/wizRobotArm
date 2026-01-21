// RobotArm.cpp
#include "RobotArm.h"
#include <assert.h> // For assert() in PCA9685.cpp

#define PCA9685_I2C_BASE_MODULE_ADDRESS (byte)0x40
#define PCA9685_I2C_BASE_MODULE_ADRMASK (byte)0x3F
#define PCA9685_I2C_BASE_PROXY_ADDRESS  (byte)0xE0
#define PCA9685_I2C_BASE_PROXY_ADRMASK  (byte)0xFE

// Register addresses from data sheet
#define PCA9685_MODE1_REG               (byte)0x00
#define PCA9685_MODE2_REG               (byte)0x01
#define PCA9685_SUBADR1_REG             (byte)0x02
#define PCA9685_SUBADR2_REG             (byte)0x03
#define PCA9685_SUBADR3_REG             (byte)0x04
#define PCA9685_ALLCALL_REG             (byte)0x05
#define PCA9685_LED0_REG                (byte)0x06          // Start of LEDx regs, 4B per reg, 2B on phase, 2B off phase, little-endian
#define PCA9685_PRESCALE_REG            (byte)0xFE
#define PCA9685_ALLLED_REG              (byte)0xFA

// Mode1 register values
#define PCA9685_MODE1_RESTART           (byte)0x80
#define PCA9685_MODE1_EXTCLK            (byte)0x40
#define PCA9685_MODE1_AUTOINC           (byte)0x20
#define PCA9685_MODE1_SLEEP             (byte)0x10
#define PCA9685_MODE1_SUBADR1           (byte)0x08
#define PCA9685_MODE1_SUBADR2           (byte)0x04
#define PCA9685_MODE1_SUBADR3           (byte)0x02
#define PCA9685_MODE1_ALLCALL           (byte)0x01

// Mode2 register values
#define PCA9685_MODE2_OUTDRV_TPOLE      (byte)0x04
#define PCA9685_MODE2_INVRT             (byte)0x10
#define PCA9685_MODE2_OUTNE_TPHIGH      (byte)0x01
#define PCA9685_MODE2_OUTNE_HIGHZ       (byte)0x02
#define PCA9685_MODE2_OCH_ONACK         (byte)0x08

#define PCA9685_SW_RESET                (byte)0x06          // Sent to address 0x00 to reset all devices on Wire line
#define PCA9685_PWM_FULL                (uint16_t)0x1000    // Special value for full on/full off LEDx modes
#define PCA9685_PWM_MASK                (uint16_t)0x0FFF    // Mask for 12-bit/4096 possible phase positions

#ifndef PCA9685_I2C_BUFFER_LENGTH
#define PCA9685_I2C_BUFFER_LENGTH             32
#endif

// PCA9685 Implementation
void PCA9685::resetDevices() {
    Wire.beginTransmission(0x00);
    Wire.write(PCA9685_SW_RESET);
    Wire.endTransmission();
    delayMicroseconds(10);
}

PCA9685::PCA9685(byte i2cAddress, TwoWire& i2cWire, uint32_t i2cSpeed)
    : _i2cAddress(i2cAddress),
      _i2cWire(&i2cWire),
      _i2cSpeed(i2cSpeed),
      _driverMode(PCA9685_OutputDriverMode_Undefined),
      _enabledMode(PCA9685_OutputEnabledMode_Undefined),
      _disabledMode(PCA9685_OutputDisabledMode_Undefined),
      _updateMode(PCA9685_ChannelUpdateMode_Undefined),
      _phaseBalancer(PCA9685_PhaseBalancer_Undefined),
      _isProxyAddresser(false),
      _lastI2CError(0)
{}

void PCA9685::init(PCA9685_OutputDriverMode driverMode,
                   PCA9685_OutputEnabledMode enabledMode,
                   PCA9685_OutputDisabledMode disabledMode,
                   PCA9685_ChannelUpdateMode updateMode,
                   PCA9685_PhaseBalancer phaseBalancer) {
    if (_isProxyAddresser) return;

    _driverMode = driverMode;
    _enabledMode = enabledMode;
    _disabledMode = disabledMode;
    _updateMode = updateMode;
    _phaseBalancer = phaseBalancer;

    assert(!(_driverMode == PCA9685_OutputDriverMode_OpenDrain && _disabledMode == PCA9685_OutputDisabledMode_High && "Unsupported combination"));

    byte mode2Val = getMode2Value();

    i2cWire_begin();
    writeRegister(PCA9685_MODE1_REG, PCA9685_MODE1_RESTART | PCA9685_MODE1_AUTOINC);
    writeRegister(PCA9685_MODE2_REG, mode2Val);
}

byte PCA9685::getMode2Value() {
    byte mode2Val = (byte)0x00;

    if (_driverMode == PCA9685_OutputDriverMode_TotemPole) {
        mode2Val |= PCA9685_MODE2_OUTDRV_TPOLE;
    }

    if (_enabledMode == PCA9685_OutputEnabledMode_Inverted) {
        mode2Val |= PCA9685_MODE2_INVRT;
    }

    if (_disabledMode == PCA9685_OutputDisabledMode_High) {
        mode2Val |= PCA9685_MODE2_OUTNE_TPHIGH;
    }
    else if (_disabledMode == PCA9685_OutputDisabledMode_Floating) {
        mode2Val |= PCA9685_MODE2_OUTNE_HIGHZ;
    }

    if (_updateMode == PCA9685_ChannelUpdateMode_AfterAck) {
        mode2Val |= PCA9685_MODE2_OCH_ONACK;
    }

    return mode2Val;
}

void PCA9685::setPWMFrequency(float pwmFrequency) {
    if (pwmFrequency < 0 || _isProxyAddresser) return;

    int preScalerVal = (25000000 / (4096 * pwmFrequency)) - 1;
    if (preScalerVal > 255) preScalerVal = 255;
    if (preScalerVal < 3) preScalerVal = 3;

    byte mode1Reg = readRegister(PCA9685_MODE1_REG);
    writeRegister(PCA9685_MODE1_REG, (mode1Reg = (mode1Reg & ~PCA9685_MODE1_RESTART) | PCA9685_MODE1_SLEEP));
    writeRegister(PCA9685_PRESCALE_REG, (byte)preScalerVal);

    writeRegister(PCA9685_MODE1_REG, (mode1Reg = (mode1Reg & ~PCA9685_MODE1_SLEEP) | PCA9685_MODE1_RESTART));
    delayMicroseconds(500);
}

void PCA9685::setPWMFreqServo() {
    setPWMFrequency(50);
}

void PCA9685::setChannelPWM(int channel, uint16_t pwmAmount) {
    if (channel < 0 || channel > 15) return;

    writeChannelBegin(channel);

    uint16_t phaseBegin, phaseEnd;
    getPhaseCycle(channel, pwmAmount, &phaseBegin, &phaseEnd);

    writeChannelPWM(phaseBegin, phaseEnd);

    writeChannelEnd();
}

void PCA9685::getPhaseCycle(int channel, uint16_t pwmAmount, uint16_t *phaseBegin, uint16_t *phaseEnd) {
    *phaseBegin = 0; 

    if (pwmAmount == 0) {
        *phaseEnd = PCA9685_PWM_FULL;
    }
    else if (pwmAmount >= PCA9685_PWM_FULL) {
        *phaseBegin |= PCA9685_PWM_FULL;
        *phaseEnd = 0;
    }
    else {
        *phaseEnd = (*phaseBegin + pwmAmount) & PCA9685_PWM_MASK;
    }
}

void PCA9685::writeChannelBegin(int channel) {
    byte regAddress;
    regAddress = PCA9685_LED0_REG + (channel * 0x04);
    i2cWire_beginTransmission(_i2cAddress);
    i2cWire_write(regAddress);
}

void PCA9685::writeChannelPWM(uint16_t phaseBegin, uint16_t phaseEnd) {
    i2cWire_write(lowByte(phaseBegin));
    i2cWire_write(highByte(phaseBegin));
    i2cWire_write(lowByte(phaseEnd));
    i2cWire_write(highByte(phaseEnd));
}

void PCA9685::writeChannelEnd() {
    _i2cWire->endTransmission(); 
}

void PCA9685::writeRegister(byte regAddress, byte value) {
    i2cWire_beginTransmission(_i2cAddress);
    i2cWire_write(regAddress);
    i2cWire_write(value);
    _i2cWire->endTransmission();
}

byte PCA9685::readRegister(byte regAddress) {
    i2cWire_beginTransmission(_i2cAddress);
    i2cWire_write(regAddress);
    if (_i2cWire->endTransmission()) { 
        return 0;
    }

    _i2cWire->requestFrom((uint8_t)_i2cAddress, 1); 
    while (!_i2cWire->available()); 
    byte retVal = _i2cWire->read(); 
    return retVal;
}

void PCA9685::i2cWire_begin() {
    _lastI2CError = 0;
    _i2cWire->setClock(_i2cSpeed);
}

void PCA9685::i2cWire_beginTransmission(uint8_t addr) {
    _lastI2CError = 0;
    _i2cWire->beginTransmission(addr);
}

uint8_t PCA9685::i2cWire_endTransmission(void) {
    return (_lastI2CError = _i2cWire->endTransmission());
}

uint8_t PCA9685::i2cWire_requestFrom(uint8_t addr, uint8_t len) {
    return _i2cWire->requestFrom(addr, (size_t)len);
}

size_t PCA9685::i2cWire_write(uint8_t data) {
    return _i2cWire->write(data);
}

uint8_t PCA9685::i2cWire_read(void) {
    return (uint8_t)(_i2cWire->read() & 0xFF);
}


// PCA9685_ServoEval Implementation
PCA9685_ServoEval::PCA9685_ServoEval(uint16_t minPWMAmount, uint16_t maxPWMAmount)
    : _coeff(NULL), _isCSpline(false)
{
    minPWMAmount = min(minPWMAmount, PCA9685_PWM_FULL);
    maxPWMAmount = constrain(maxPWMAmount, minPWMAmount, PCA9685_PWM_FULL);

    _coeff = new float[2];
    _isCSpline = false;

    _coeff[0] = minPWMAmount;
    _coeff[1] = (maxPWMAmount - minPWMAmount) / 180.0f;
}

PCA9685_ServoEval::~PCA9685_ServoEval() {
    if (_coeff) { delete[] _coeff; _coeff = NULL; }
}

uint16_t PCA9685_ServoEval::pwmForAngle(float angle) {
    float retVal;
    angle = constrain(angle, 0, 180); 

    if (!_isCSpline) {
        retVal = _coeff[0] + (_coeff[1] * angle);
    }
    else {
        retVal = _coeff[0] + (_coeff[1] * angle); 
    }

    return (uint16_t)min((uint16_t)roundf(retVal), PCA9685_PWM_FULL);
}

// ServoMotor Implementation
ServoMotor::ServoMotor(PCA9685& pca, int channel, uint16_t minPWMAmount, uint16_t maxPWMAmount)
    : _pca(pca), _channel(channel), _servoEval(minPWMAmount, maxPWMAmount) {}

void ServoMotor::setPosition(int angle) {
    uint16_t pwmValue = _servoEval.pwmForAngle(angle);
    _pca.setChannelPWM(_channel, pwmValue);
}

void ServoMotor::release() {
    _pca.setChannelPWM(_channel, 0); 
}


// RobotArm Implementation
RobotArm::RobotArm(uint8_t i2cAddress)
    : _pca(i2cAddress),
      _s1(_pca, 4), 
      _s2(_pca, 5), 
      _s3(_pca, 6), 
      _s4(_pca, 7)  
{
    // Constructor initializes member objects
}

void RobotArm::begin() {
    Serial.begin(115200);
    Wire.begin();

    _pca.init();
    _pca.setPWMFrequency(50);

    // Set joystick pins as input
    pinMode(JOY_LEFT_Y_PIN, INPUT);
    pinMode(JOY_LEFT_X_PIN, INPUT);
    pinMode(JOY_RIGHT_Y_PIN, INPUT);
    pinMode(JOY_RIGHT_B_PIN, INPUT_PULLUP); 

    // Power the right joystick module
    pinMode(POWER_JOY_RIGHT_VCC_PIN, OUTPUT);
    digitalWrite(POWER_JOY_RIGHT_VCC_PIN, HIGH);
    pinMode(POWER_JOY_RIGHT_GND_PIN, OUTPUT);
    digitalWrite(POWER_JOY_RIGHT_GND_PIN, LOW);

    // Set initial servo positions
    _s1.setPosition(_num1_rightArm);
    delay(200);
    _s2.setPosition(_num2_baseRotate);
    delay(200);
    _s3.setPosition(60); 
    delay(200);
    _s4.setPosition(_num4_leftArm);
    delay(200);
}

void RobotArm::update() {
    _readJoystickValues();

    _baseplate_rotate_logic();
    _clamp_claw_logic();
    _left_arm_logic();
    _right_arm_logic();

    Serial.print("Left_Y analog signal:"); Serial.println(_Left_Y_val);
    Serial.print("Left_X analog signal:"); Serial.println(_Left_X_val);
    Serial.print("Right_Y analog signal:"); Serial.println(_Right_Y_val);
    Serial.print("Right_B digital signal:"); Serial.println(_Right_B_val);
}

void RobotArm::_readJoystickValues() {
    _Left_Y_val = analogRead(JOY_LEFT_Y_PIN);
    _Left_X_val = analogRead(JOY_LEFT_X_PIN);
    _Right_Y_val = analogRead(JOY_RIGHT_Y_PIN);
    _Right_B_val = digitalRead(JOY_RIGHT_B_PIN);
}

void RobotArm::_baseplate_rotate_logic() {
    if (_Left_X_val < 400) {
        _num2_baseRotate--;
        _s2.setPosition(_num2_baseRotate);
        delay(5);
        if (_num2_baseRotate <= 30) {
            _num2_baseRotate = 30; 
            _s2.setPosition(_num2_baseRotate);
            delay(200);
        }
    }
    if (_Left_X_val > 3600) {
        _num2_baseRotate++;
        _s2.setPosition(_num2_baseRotate);
        delay(5);
        if (_num2_baseRotate >= 150) {
            _num2_baseRotate = 150; 
            _s2.setPosition(_num2_baseRotate);
            delay(200);
        }
    }
}

void RobotArm::_clamp_claw_logic() {
    if (_Right_B_val == HIGH) { 
        _s3.setPosition(180);
        delay(2);
    }
    if (_Right_B_val == LOW) { 
        _s3.setPosition(60);
        delay(2);
    }
}

void RobotArm::_left_arm_logic() {
    if (_Left_Y_val > 3600) {
        _num4_leftArm++;
        _s4.setPosition(_num4_leftArm);
        delay(5);
        if (_num4_leftArm >= 160) {
            _num4_leftArm = 160; 
            _s4.setPosition(_num4_leftArm);
            delay(200);
        }
    }

    if (_Left_Y_val < 400) {
        _num4_leftArm--;
        _s4.setPosition(_num4_leftArm);
        delay(5);
        if (_num4_leftArm <= 35) {
            _num4_leftArm = 35; 
            _s4.setPosition(_num4_leftArm);
            delay(200);
        }
    }
}

void RobotArm::_right_arm_logic() {
    if (_Right_Y_val > 3200) {
        _num1_rightArm--;
        _s1.setPosition(_num1_rightArm);
        delay(5);
        if (_num1_rightArm <= 0) {
            _num1_rightArm = 0; 
            _s1.setPosition(_num1_rightArm);
            delay(200);
        }
    }
    if (_Right_Y_val < 400) {
        _num1_rightArm++;
        _s1.setPosition(_num1_rightArm);
        delay(5);
        if (_num1_rightArm >= 180) {
            _num1_rightArm = 180; 
            _s1.setPosition(_num1_rightArm);
            delay(200);
        }
    }
}

// High-level control functions for Scratch-like block coding
void RobotArm::setRightArmAngle(int angle) {
    _num1_rightArm = constrain(angle, 0, 180);
    _s1.setPosition(_num1_rightArm);
}

void RobotArm::setBaseRotateAngle(int angle) {
    _num2_baseRotate = constrain(angle, 30, 150);
    _s2.setPosition(_num2_baseRotate);
}

void RobotArm::setClawAngle(int angle) {
    _s3.setPosition(constrain(angle, 60, 180));
}

void RobotArm::setLeftArmAngle(int angle) {
    _num4_leftArm = constrain(angle, 35, 160); 
    _s4.setPosition(_num4_leftArm);
}

void RobotArm::moveRightArm(int direction) {
    if (direction > 0) { 
        _num1_rightArm = constrain(_num1_rightArm + 1, 0, 180);
    } else if (direction < 0) { 
        _num1_rightArm = constrain(_num1_rightArm - 1, 0, 180);
    }
    _s1.setPosition(_num1_rightArm);
    delay(5); 
}

void RobotArm::moveBase(int direction) {
    if (direction > 0) { 
        _num2_baseRotate = constrain(_num2_baseRotate + 1, 30, 150);
    } else if (direction < 0) { 
        _num2_baseRotate = constrain(_num2_baseRotate - 1, 30, 150);
    }
    _s2.setPosition(_num2_baseRotate);
    delay(5); 
}

void RobotArm::moveLeftArm(int direction) {
    if (direction > 0) { 
        _num4_leftArm = constrain(_num4_leftArm + 1, 35, 160);
    } else if (direction < 0) { 
        _num4_leftArm = constrain(_num4_leftArm - 1, 35, 160);
    }
    _s4.setPosition(_num4_leftArm);
    delay(5); 
}

void RobotArm::openClaw() {
    _s3.setPosition(180);
    delay(2);
}

void RobotArm::closeClaw() {
    _s3.setPosition(60);
    delay(2);
}
