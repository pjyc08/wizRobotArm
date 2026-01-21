/*  Arduino Library for the PCA9685 16-Channel PWM Driver Module.
    Copyright (C) 2016-2020 NachtRaveVL     <nachtravevl@gmail.com>
    Copyright (C) 2012 Kasper Skårhøj       <kasperskaarhoj@gmail.com>
    PCA9685 Main
*/

#ifndef _PCA9685_H
#define _PCA9685_H

#include <Arduino.h>
#include <Wire.h>

#ifndef PCA9685_I2C_BUFFER_LENGTH
#define PCA9685_I2C_BUFFER_LENGTH             32
#endif

// Uncomment to enable debugging output.
//#define PCA9685_ENABLE_DEBUG_OUTPUT

// Uncomment to swap the high and low byte write order to the PCA9685. Used for old firmware.
//#define PCA9685_SWAP_PWM_BEG_END_REGS

// Uncomment to enable software I2C support.
//#define PCA9685_USE_SOFTWARE_I2C

// Output driver types (MODE2_OUTDRV)
enum PCA9685_OutputDriverMode {
    PCA9685_OutputDriverMode_OpenDrain = 0,     // Open-drain structure
    PCA9685_OutputDriverMode_TotemPole = 1,     // Totem-pole structure
    PCA9685_OutputDriverMode_Undefined = -1,    // Undefined (error or unset)
    PCA9685_OutputDriverMode_Count = 2
};

// Output enabled types (MODE2_INVRT)
enum PCA9685_OutputEnabledMode {
    PCA9685_OutputEnabledMode_Normal = 0,       // Output logic state not inverted
    PCA9685_OutputEnabledMode_Inverted = 1,     // Output logic state inverted
    PCA9685_OutputEnabledMode_Undefined = -1,   // Undefined (error or unset)
    PCA9685_OutputEnabledMode_Count = 2
};

// Output disabled types (MODE2_OUTNE)
enum PCA9685_OutputDisabledMode {
    PCA9685_OutputDisabledMode_Low = 0,         // Output set to LOW (logic 0)
    PCA9685_OutputDisabledMode_High = 1,        // Output set to HIGH (logic 1)
    PCA9685_OutputDisabledMode_Floating = 2,    // Output set to high-impedance
    PCA9685_OutputDisabledMode_Undefined = -1,  // Undefined (error or unset)
    PCA9685_OutputDisabledMode_Count = 3
};

// Channel update types (MODE2_OCH)
enum PCA9685_ChannelUpdateMode {
    PCA9685_ChannelUpdateMode_AfterStop = 0,    // Outputs change on I2C Stop command
    PCA9685_ChannelUpdateMode_AfterAck = 1,     // Outputs change on I2C Acknowledge
    PCA9685_ChannelUpdateMode_Undefined = -1,   // Undefined (error or unset)
    PCA9685_ChannelUpdateMode_Count = 2
};

// Phase balancer types
enum PCA9685_PhaseBalancer {
    PCA9685_PhaseBalancer_None = 0,             // No phase shift
    PCA9685_PhaseBalancer_Linear = 1,           // Linear phase shift based on channel #
    PCA9685_PhaseBalancer_Undefined = -1,       // Undefined (error or unset)
    PCA9685_PhaseBalancer_Count = 2
};

class PCA9685 {
public:
    // If you wish to control all of your PCA9685 devices using a single "Software Reset"
    // you must call this method. All devices on the same I2C bus will have their data
    // reset to power-up defaults. Once you issue this command, you must wait for
    // 10 microseconds for all devices to reset, then set their PWM frequencies.
    // Lastly, you must call init() or initAsProxyAddresser() on each device to bring
    // them into a known good mode.
    static void resetDevices();

#ifndef PCA9685_USE_SOFTWARE_I2C

    // Constructor - pass an I2C address between 0x40 and 0x7F, and an optional TwoWire instance.
    PCA9685(byte i2cAddress = 0x40, TwoWire& i2cWire = Wire, uint32_t i2cSpeed = 400000);
    // Constructor - pass an I2C TwoWire instance, and an optional I2C address.
    PCA9685(TwoWire& i2cWire, uint32_t i2cSpeed = 400000, byte i2cAddress = 0x40);

#else

    // Constructor - pass an I2C address between 0x40 and 0x7F
    PCA9685(byte i2cAddress = 0x40);

#endif // /ifndef PCA9685_USE_SOFTWARE_I2C

    // init() - initializes the PCA9685 in a known good mode and returns its I2C address.
    // The device output driver mode (open-drain or totem-pole), enabled mode (normal or inverted),
    // and disabled mode (low, high, or floating) are set as well. You will be able to set
    // the PWM frequency after this call, if you wish to change it.
    void init(PCA9685_OutputDriverMode driverMode = PCA9685_OutputDriverMode_TotemPole,
              PCA9685_OutputEnabledMode enabledMode = PCA9685_OutputEnabledMode_Normal,
              PCA9685_OutputDisabledMode disabledMode = PCA9685_OutputDisabledMode_Floating,
              PCA9685_ChannelUpdateMode updateMode = PCA9685_ChannelUpdateMode_AfterStop,
              PCA9685_PhaseBalancer phaseBalancer = PCA9685_PhaseBalancer_None);

    // init() - same as above but with an alternate parameter order.
    void init(PCA9685_PhaseBalancer phaseBalancer,
              PCA9685_OutputDriverMode driverMode = PCA9685_OutputDriverMode_TotemPole,
              PCA9685_OutputEnabledMode enabledMode = PCA9685_OutputEnabledMode_Normal,
              PCA9685_OutputDisabledMode disabledMode = PCA9685_OutputDisabledMode_Floating,
              PCA9685_ChannelUpdateMode updateMode = PCA9685_ChannelUpdateMode_AfterStop);

    // initAsProxyAddresser() - Initializes this instance as a proxy addresser, meaning that
    // it will not communicate with any PCA9685 device, but will allow for managing the
    // special "All Call", "Sub1", "Sub2", and "Sub3" I2C addresses.
    void initAsProxyAddresser();

    // getI2CAddress() - returns the 7-bit I2C address of the device (or proxy address).
    byte getI2CAddress();

    // getI2CSpeed() - returns the I2C speed of the device (or proxy address).
    uint32_t getI2CSpeed();

    // getOutputDriverMode() - returns the output driver mode of the device.
    PCA9685_OutputDriverMode getOutputDriverMode();

    // getOutputEnabledMode() - returns the output enabled mode of the device.
    PCA9685_OutputEnabledMode getOutputEnabledMode();

    // getOutputDisabledMode() - returns the output disabled mode of the device.
    PCA9685_OutputDisabledMode getOutputDisabledMode();

    // getChannelUpdateMode() - returns the channel update mode of the device.
    PCA9685_ChannelUpdateMode getChannelUpdateMode();

    // getPhaseBalancer() - returns the phase balancer of the device.
    PCA9685_PhaseBalancer getPhaseBalancer();

    // setPWMFrequency() - sets the PWM frequency for all channels.
    // The supplied frequency can be any value between 24 and 1526 Hz. Note that the actual
    // frequency generated by the PCA9685 will be slightly different than what is passed
    // in; use getPWMFrequency() to determine what the actual frequency is.
    void setPWMFrequency(float pwmFrequency);

    // setPWMFreqServo() - sets the PWM frequency to 50hz, which is ideal for servos.
    void setPWMFreqServo();

    // setChannelOn() - turns on a channel (i.e. to 100% duty cycle).
    // The channel is always fully on (no PWM pulse) and ignores the pwmFrequency.
    void setChannelOn(int channel);

    // setChannelOff() - turns off a channel (i.e. to 0% duty cycle).
    // The channel is always fully off (no PWM pulse) and ignores the pwmFrequency.
    void setChannelOff(int channel);

    // setChannelPWM() - sets a channel to a specific PWM amount (0-4095).
    // The channel's PWM pulse will begin at the start of the PWM cycle (0) and end
    // at the specified pwmAmount.
    void setChannelPWM(int channel, uint16_t pwmAmount);

    // setChannelsPWM() - sets multiple channels to specific PWM amounts (0-4095).
    // The channel's PWM pulse will begin at the start of the PWM cycle (0) and end
    // at the specified pwmAmount. For use with a channel incrementing loop that
    // can pass multiple channel PWM values at once.
    void setChannelsPWM(int begChannel, int numChannels, const uint16_t *pwmAmounts);

    // setAllChannelsPWM() - sets all channels to a specific PWM amount (0-4095).
    void setAllChannelsPWM(uint16_t pwmAmount);

    // getChannelPWM() - retrieves the PWM amount (0-4095) from a channel.
    uint16_t getChannelPWM(int channel);

    // enableAllCallAddress() - allows this device to respond to the special "All Call" I2C address.
    void enableAllCallAddress(byte i2cAddressAllCall = 0xE0);

    // enableSub1Address() - allows this device to respond to the special "Sub1" I2C address.
    void enableSub1Address(byte i2cAddressSub1 = 0xE2);

    // enableSub2Address() - allows this device to respond to the special "Sub2" I2C address.
    void enableSub2Address(byte i2cAddressSub2 = 0xE4);

    // enableSub3Address() - allows this device to respond to the special "Sub3" I2C address.
    void enableSub3Address(byte i2cAddressSub3 = 0xE8);

    // disableAllCallAddress() - disallows this device from responding to the special "All Call" I2C address.
    void disableAllCallAddress();

    // disableSub1Address() - disallows this device from responding to the special "Sub1" I2C address.
    void disableSub1Address();

    // disableSub2Address() - disallows this device from responding to the special "Sub2" I2C address.
    void disableSub2Address();

    // disableSub3Address() - disallows this device from responding to the special "Sub3" I2C address.
    void disableSub3Address();

    // enableExtClockLine() - allows the device to use an external clock source for PWM frequency timing.
    void enableExtClockLine();

    // getLastI2CError() - returns the last I2C error. (0 = no error)
    byte getLastI2CError();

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

#ifdef PCA9685_ENABLE_DEBUG_OUTPUT
    int getWireInterfaceNumber();
    void checkForErrors();
#endif

    byte _i2cAddress;
#ifndef PCA9685_USE_SOFTWARE_I2C
    TwoWire* _i2cWire;
    uint32_t _i2cSpeed;
#else
    size_t _readBytes;
#endif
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
    PCA9685_ServoEval(uint16_t minPWMAmount = 100, uint16_t maxPWMAmount = 500);
    PCA9685_ServoEval(uint16_t minPWMAmount, uint16_t midPWMAmount, uint16_t maxPWMAmount);
    ~PCA9685_ServoEval();

    uint16_t pwmForAngle(float angle);
    uint16_t pwmForSpeed(float speed);

protected:
    float *_coeff;
    bool _isCSpline;
};

#endif // _PCA9685_H