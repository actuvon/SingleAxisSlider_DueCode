/* StepperDrivers.h
 *
 * Fast, template-based abstraction for stepper drivers
 */

#ifndef STEPPER_DRIVERS_H
#define STEPPER_DRIVERS_H

class GenericPin {
    void (*Setup) ();
    void (*SetHigh)();
    void (*SetLow)();
    bool (*Read)();

    inline void Set(bool val){
        if(val && SetHigh) SetHigh();
        else if(!val && SetLow) SetLow();
    }
};

template<volatile uint32_t* TSetReg,
         volatile uint32_t* TClearReg,
         volatile uint32_t* TReadReg,
         uint32_t PinMask>
class FastPin {
public:
    static inline void setHigh() { *TSetReg = PinMask; }
    static inline void setLow() { *TClearReg = PinMask; }

    static inline bool read() { return (*TReadReg & PinMask) != 0; }

    static inline void set(bool state) {
        if (state) setHigh();
        else setLow();
    }
};

template<typename TStepPin, typename TDirPin>
class DRV8825_Driver {
public:
    // Compile-time constants - zero runtime overhead, as fast as #define
    static constexpr uint16_t WAIT_AFTER_DIR_CHANGE_US = 2;    // 650ns min, using 2us for safety
    static constexpr uint16_t WAIT_AFTER_ENABLE_US = 2;        // using 2us for safety
    static constexpr uint16_t WAIT_AFTER_WAKE_US = 2000;       // 1.7ms min, using 2ms for safety
    static constexpr uint16_t WAIT_AFTER_RESET_US = 10;        // using 10us for safety
    static constexpr uint16_t WAIT_AFTER_MODE_CHANGE_US = 10;  // using 10us for safety
    static constexpr uint16_t MIN_STEP_PULSE_US = 20;          // 1.9us min, using 20us for safety

    DRV8825_Driver(GenericPin pinNEnable, GenericPin pinNSleep, GenericPin pinNReset, 
        GenericPin pinNFault, GenericPin pinM0, GenericPin pinM1, GenericPin pinM2, 
        GenericPin pinStep, GenericPin pinDirection);

    using StepPin = TStepPin;
    using DirPin = TDirPin;

    bool begin();  // Initialize pins; report success

    void Enable();
    void Disable();
    bool isEnabled() const;

    void Sleep();
    void Wake();
    bool isSleeping() const;

    void (*DelayMicrosecondsFunction)(unsigned int);
    bool Reset();

    void getFault();

    bool setMicrosteppingMode(uint16_t microsteps);

private:
    GenericPin _pinNEnable;
    GenericPin _pinNSleep;
    GenericPin _pinNReset;
    GenericPin _pinNFault;
    GenericPin _pinM0;
    GenericPin _pinM1;
    GenericPin _pinM2;
    GenericPin _pinStep;
    GenericPin _pinDirection;
};

// Include template implementations
#include "StepperDrivers.hpp"

#endif // STEPPER_DRIVERS_H
