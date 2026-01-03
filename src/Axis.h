/* Axis.h
 *
 * Axis control class for stepper motor motion control
 */

#ifndef AXIS_H
#define AXIS_H

#include <Arduino.h>

// Pin definitions (from main.cpp)
extern const int PIN_M1_NSLEEP;
extern const int PIN_M1_NEN;
extern const int PIN_M1_NRESET;
extern const int PIN_M1_M0;
extern const int PIN_M1_M1;
extern const int PIN_M1_M2;
extern const int PIN_M1_STEP;
extern const int PIN_M1_DIR;

// Macros for direct pin manipulation
#define SET_M1_STEP_PIN_HIGH PIOC->PIO_ODSR |=  PIO_ODSR_P19
#define SET_M1_STEP_PIN_LOW  PIOC->PIO_ODSR &= ~PIO_ODSR_P19
#define SET_M1_DIR_PIN_HIGH  PIOC->PIO_ODSR |=  PIO_ODSR_P15
#define SET_M1_DIR_PIN_LOW   PIOC->PIO_ODSR &= ~PIO_ODSR_P15

// Motion buffer size - DO NOT CHANGE FROM 128. Bitwise rollover logic depends on this.
#define MOTION_PLAN_BUFF_SIZE 128

// Step journal for debugging
#define STEPS_PER_ENTRY 20
#define NUM_SEGS_RECORDED 5

// No direction changes allowed inside a single motion segment
struct MotionSegment {
    int8_t direction = 0;            // positive towards the motor, negative towards the flange
    uint32_t steps = 0;              // Number of steps in the segment
    int32_t initialVelocity_un_s = 0;// Start at this velocity
    int32_t targetVelocity_un_s = 0; // Try to get to this velocity (microsteps per second) and stay there. Positive towards the motor.
    int32_t accel_un_s2 = 0;         // Acceleration rate to work towards (in units of microsteps per second squared). Positive towards the motor.
};

struct StepRecord {
  int8_t direction = 0;
  double acc;
  double vel;
  double err;
  double det;
  double stepTime = 0;
};


/*
TODO:
  - Make the motion plan buffer more of a 'private queue' by hiding the internals, and providing 'push' and 'pop' accessors.
    If the queue is empty, we pop a nullptr to indicate that the motion plan is empty. If the queue is full, the push function returns false.
    If the queue is not full, the push function returns a pointer to the segment that was just pushed, which will now be the last planned segment.
*/
class Axis {
private:
  /* Kinematics - mm-based parameters (user-facing) */
  double _maxVelocity_mm_s;
  double _minVelocity_mm_s;
  double _maxAcceleration_mm_s2;
  double _dispPerRev_mm_rev;
  double _fullStepsPerRevolution_n_rev;
  uint8_t _microStepMultiplier_un_n;

  /* Kinematics - derived parameters (calculated from mm-based) */
  uint32_t _stepsPerDisp_un_mm;      // Microsteps per mm (derived from mechanical params and microstepping)
  double _maxVelocity_un_s;
  double _minVelocity_un_s;
  uint32_t _maxStepPeriod_us;
  uint32_t _minStepPeriod_us;

  /* DRV8825 Stepper Driver Controls (Pin state variables) */
  bool _DRV_dirPinState = 1; // DIR 1 goes towards the motor and DIR 0 goes towards the flange bearing
  bool _DRV_nEnPinState = 1; // 0 to enable, 1 to disable
  bool _DRV_nSleepPinState = 0; // 0 to sleep, 1 to wake
  bool _DRV_nResetPinState = 1; // 0 to reset, 1 for normal operation
  bool _DRV_m0PinState = 1; // Microstepping options. Mode2 is the MSB. Zero is full stepping. 5, 6, or 7 is 1/32 microstepping.
  bool _DRV_m1PinState = 1; // Set all to 0 for no microstepping
  bool _DRV_m2PinState = 1; // Set all to 1 for 1/32 microstepping

public:
  // Public members that need to be accessed by ISR and commands
  int Position_steps = 0; // Our position in step units - assuming that we NEVER change our microstepping settings during runtime
  volatile int8_t Dir_logical = 0; // Current motor direction (logical) : 1 goes towards the motor and -1 goes towards the flange

  bool Stopped = true; // Indicate whether we are moving or stopped
  bool ActiveHoldWhenStopped = false; // When set to true, the motor will actively hold its position when stopped.
  uint32_t StepPeriod_us = (uint32_t)-1; // Step period (us), effectively our current velocity (time between motor steps)

  volatile bool stopAllFlag = false; // Set to true to cancel all motion and clear buffers

  volatile MotionSegment MotionPlan[MOTION_PLAN_BUFF_SIZE]; // The ISR will automatically execute any motion plan placed here. ROLLING BUFFER.
  volatile uint8_t _currentSegmentIX = 0; // The current (physically running) index of the rolling MotionPlan buffer.
  volatile uint8_t _nextUnplannedSegmentIX = 0; // The next available index in the MotionPlan buffer that hasn't already been scheduled. When this matches the current segment, we know it's time to stop and wait.

  // Step journal for debugging
  volatile StepRecord StepJournal[NUM_SEGS_RECORDED][STEPS_PER_ENTRY];
  volatile uint8_t stepCount = 0;
  volatile int8_t segCount = -1;

  // Constructor - takes mm-based kinematic parameters
  Axis(double maxVel_mm_s, double minVel_mm_s, double maxAccel_mm_s2,
       double dispPerRev_mm, double fullStepsPerRev, uint8_t microStepMultiplier);

  // Getters for kinematic parameters
  double getMaxVelocity_mm_s() const { return _maxVelocity_mm_s; }
  double getMinVelocity_mm_s() const { return _minVelocity_mm_s; }
  double getMaxAcceleration_mm_s2() const { return _maxAcceleration_mm_s2; }
  uint8_t getMicroStepMultiplier() const { return _microStepMultiplier_un_n; }
  uint32_t getStepsPerDisp_un_mm() const { return _stepsPerDisp_un_mm; }
  double getMaxVelocity_un_s() const { return _maxVelocity_un_s; }
  double getMinVelocity_un_s() const { return _minVelocity_un_s; }
  uint32_t getMaxStepPeriod_us() const { return _maxStepPeriod_us; }
  uint32_t getMinStepPeriod_us() const { return _minStepPeriod_us; }

  // Setters for kinematic parameters
  void setMaxVelocity_mm_s(double vel);
  void setMaxAcceleration_mm_s2(double accel);

  // Update derived kinematic parameters from mm-based parameters
  void updateDerivedKinematics();

  // Debug printing
  void printBuff();

  // Schedule a motion segment into the buffer
  bool ScheduleMotionSegment(uint32_t steps, int32_t initialVelocity_un_s, int32_t targetVelocity_un_s, int32_t accel_un_s2, int8_t direction);

  // Schedule a trapezoidal move with proper accel/cruise/decel phases
  bool ScheduleTrapezoidalMove(double disp_mm, double velocity_mm_s, double accel_mm_s2);

  // DRV8825 control methods
  void setDRV_Dir(bool state);
  bool getDRV_Dir() const { return _DRV_dirPinState; }

  void setDRV_NEn(bool state);
  bool getDRV_NEn() const { return _DRV_nEnPinState; }
  void enableMotor() { setDRV_NEn(LOW); }
  void disableMotor() { setDRV_NEn(HIGH); }

  void setDRV_NSleep(bool state);
  bool getDRV_NSleep() const { return _DRV_nSleepPinState; }
  void wakeMotor() { setDRV_NSleep(HIGH); }
  void sleepMotor() { setDRV_NSleep(LOW); }

  void setDRV_NReset(bool state);
  bool getDRV_NReset() const { return _DRV_nResetPinState; }
  void resetDriver();

  void setDRV_M0(bool state);
  bool getDRV_M0() const { return _DRV_m0PinState; }

  void setDRV_M1(bool state);
  bool getDRV_M1() const { return _DRV_m1PinState; }

  void setDRV_M2(bool state);
  bool getDRV_M2() const { return _DRV_m2PinState; }

  // Set microstepping by denominator: 1=full, 2=1/2, 4=1/4, 8=1/8, 16=1/16, 32=1/32
  void setMicrosteppingMode(uint8_t denominator);

  void Stop();
  void Go();

  // Cancel all motion, clear buffers, zero out current segment
  void STOP_ALL();

  // Initialize hardware pins and configure driver
  void begin();

  // Stepper controller ISR - called from timer interrupt
  void StepperControllerISR();

  // Step journal debugging
  void printStepJournal();
  void clearStepJournal();
};

#endif // AXIS_H
