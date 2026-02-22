/* StepperDrivers.hpp
 *
 * Template implementation for stepper driver classes
 * This file is included at the end of StepperDrivers.h
 *
 * NOTE: This file should never be included directly - it's automatically
 * included by StepperDrivers.h. If you see red squiggles here in VS Code,
 * that's just IntelliSense being confused - the code compiles fine.
 */

#ifndef STEPPER_DRIVERS_HPP
#define STEPPER_DRIVERS_HPP

// Constructor
template<typename TStepPin, typename TDirPin>
DRV8825_Driver<TStepPin, TDirPin>::DRV8825_Driver(GenericPin pinNEnable, GenericPin pinNSleep, 
  GenericPin pinNReset, GenericPin pinNFault, GenericPin pinM0, GenericPin pinM1, GenericPin pinM2, 
  GenericPin pinStep, GenericPin pinDirection)
  : _pinNEnable(pinNEnable), _pinNSleep(pinNSleep), _pinNReset(pinNReset), _pinNFault(pinNFault),
    _pinM0(pinM0), _pinM1(pinM1), _pinM2(pinM2), _pinStep(pinStep), _pinDirection(pinDirection)
{
}

template<typename TStepPin, typename TDirPin>
void DRV8825_Driver<TStepPin, TDirPin>::begin() {
  if(_pinNEnable.Setup) _pinNEnable.Setup(); else return false;
  if(_pinNSleep.Setup) _pinNSleep.Setup(); else return false;
  if(_pinNReset.Setup) _pinNReset.Setup(); else return false;
  if(_pinNFault.Setup) _pinNFault.Setup(); else return false;
  if(_pinM0.Setup) _pinM0.Setup(); else return false;
  if(_pinM1.Setup) _pinM1.Setup(); else return false;
  if(_pinM2.Setup) _pinM2.Setup(); else return false;
  if(_pinStep.Setup) _pinStep.Setup(); else return false;
  if(_pinDirection.Setup) _pinDirection.Setup(); else return false;

  if(!_pinNEnable.SetHigh) return false;
  if(!_pinNSleep.SetHigh) return false;
  if(!_pinNReset.SetHigh) return false;
  //if(!_pinNFault.SetHigh) return false;
  if(!_pinM0.SetHigh) return false;
  if(!_pinM1.SetHigh) return false;
  if(!_pinM2.SetHigh) return false;

  if(!_pinNEnable.SetLow) return false;
  if(!_pinNSleep.SetLow) return false;
  if(!_pinNReset.SetLow) return false;
  //if(!_pinNFault.SetLow) return false;
  if(!_pinM0.SetLow) return false;
  if(!_pinM1.SetLow) return false;
  if(!_pinM2.SetLow) return false;

  if(!_pinNEnable.Read) return false;
  if(!_pinNSleep.Read) return false;
  if(!_pinNFault.Read) return false;
  if(!_pinDirection.Read) return false;
  
  if(!DelayMicrosecondsFunction) return false;

  setDirection(false);
  TStepPin::setLow();
  Enable();
  Wake();
}

template<typename TStepPin, typename TDirPin>
void DRV8825_Driver<TStepPin, TDirPin>::Enable() {
  if(_pinNEnable.SetLow) _pinNEnable.SetLow();  // Active LOW on DRV8825 (nEN pin)
}

template<typename TStepPin, typename TDirPin>
void DRV8825_Driver<TStepPin, TDirPin>::Disable() {
  if(_pinNEnable.SetHigh) _pinNEnable.SetHigh();  // Active LOW on DRV8825 (nEN pin)
}

template<typename TStepPin, typename TDirPin>
bool DRV8825_Driver<TStepPin, TDirPin>::isEnabled() const {
  return _pinNEnable.Read ? !_pinNEnable.Read() : false;
}

template<typename TStepPin, typename TDirPin>
void DRV8825_Driver<TStepPin, TDirPin>::Sleep() {
  if(_pinNSleep.SetLow) _pinNSleep.SetLow();  // Active LOW on DRV8825 (nSLEEP pin)
}

template<typename TStepPin, typename TDirPin>
void DRV8825_Driver<TStepPin, TDirPin>::Wake() {
  if(_pinNSleep.SetHigh) _pinNSleep.SetHigh();  // Active LOW on DRV8825 (nSLEEP pin)
}

template<typename TStepPin, typename TDirPin>
bool DRV8825_Driver<TStepPin, TDirPin>::isSleeping() const {
  return _pinNSleep.Read ? !_pinNSleep.Read() : false;
}

template<typename TStepPin, typename TDirPin>
bool DRV8825_Driver<TStepPin, TDirPin>::Reset() {
  if(!DelayMicrosecondsFunction) return false;
  if(_pinNReset.SetLow) _pinNReset.SetLow();
  DelayMicrosecondsFunction(WAIT_AFTER_RESET_US);
  if(_pinNReset.SetHigh) _pinNReset.SetHigh();
}

template<typename TStepPin, typename TDirPin>
bool DRV8825_Driver<TStepPin, TDirPin>::getFault() const {
  return _pinNFault.Read ? !_pinNFault.Read() : false;  // Active LOW on DRV8825
}

template<typename TStepPin, typename TDirPin>
bool DRV8825_Driver<TStepPin, TDirPin>::setMicrosteppingMode(uint16_t microsteps) {
  uint8_t m0 = 0, m1 = 0, m2 = 0;

  switch(microsteps) {
    case 1:  m0 = 0; m1 = 0; m2 = 0; break;  // Full step
    case 2:  m0 = 1; m1 = 0; m2 = 0; break;  // Half step
    case 4:  m0 = 0; m1 = 1; m2 = 0; break;  // 1/4 step
    case 8:  m0 = 1; m1 = 1; m2 = 0; break;  // 1/8 step
    case 16: m0 = 0; m1 = 0; m2 = 1; break;  // 1/16 step
    case 32: m0 = 1; m1 = 0; m2 = 1; break;  // 1/32 step
    default: return false;  // Invalid microstepping mode
  }

  _pinM0.Set(m0);
  _pinM1.Set(m1);
  _pinM2.Set(m2);

  return true;
}

#endif // STEPPER_DRIVERS_HPP
