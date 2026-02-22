/* Axis.h
 *
 * Axis control class for stepper motor motion control
 */

#ifndef AXIS_H
#define AXIS_H

// Comment this out to disable debug features for speed and memory
#define STEP_AXIS_DEBUG

#include <Arduino.h>
#include <StepperDrivers.h>

#define MOTION_PLAN_BUFF_SIZE 128 // DO NOT CHANGE FROM 128 - Motion buffer size. Bitwise rollover logic depends on 128.

// No direction changes allowed inside a single motion segment
struct MotionSegment {
    int8_t direction = 0;            // positive towards the motor, negative towards the flange
    uint32_t steps = 0;              // Number of steps in the segment
    int32_t initialVelocity_un_s = 0;// Start at this velocity
    int32_t targetVelocity_un_s = 0; // Try to get to this velocity (microsteps per second) and stay there. Positive towards the motor.
    int32_t accel_un_s2 = 0;         // Acceleration rate to work towards (in units of microsteps per second squared). Positive towards the motor.
};

#ifdef STEP_AXIS_DEBUG
// Helps us see exact step-by-step execution details during runtime
struct StepRecord {
  int8_t direction = 0;
  double acc;
  double vel;
  double err;
  double det;
  double stepTime = 0;
};
#define STEPS_PER_ENTRY 20
#define NUM_SEGS_RECORDED 5
#endif

// User-facing settings to configure a CNC axis
struct StepperAxisConfig {
  double MaxVelocity_mm_s;             // Maximum allowable velocity
  double MinVelocity_mm_s;             // Minimum allowable velocity (mm/s)
  double MaxAcceleration_mm_s2;        // Maximum allowable acceleration (mm/s/s)
  double DispPerRev_mm_rev;            // Displacement (mm) per revolution
  double FullStepsPerRevolution_n_rev; // Number of full steps per full motor revolution
  uint8_t MicroStepMultiplier_un_n;    // Number of microsteps in a full step

  StepperAxisConfig() {}
};

/*
TODO:
  - Make the motion plan buffer more of a 'private queue' by hiding the internals, and providing 'push' and 'pop' accessors.
    If the queue is empty, we pop a nullptr to indicate that the motion plan is empty. If the queue is full, the push function returns false.
    If the queue is not full, the push function returns a pointer to the segment that was just pushed, which will now be the last planned segment.
*/
template<typename TStepperDriver>
class StepperAxis {
public:
  StepperAxis(StepperAxisConfig config);

  void begin();  // Must be called before doing anything with this object

  using StepperDriver = TStepperDriver;

  // Motion planning
  bool ScheduleMotionSegment(uint32_t steps, int32_t initialVelocity_un_s, int32_t targetVelocity_un_s, int32_t accel_un_s2, int8_t direction);
  bool ScheduleTrapezoidalMove(double disp_mm, double velocity_mm_s, double accel_mm_s2);

  // Enable or disable the ISR (pausing and resuming motion)
  void Stop();
  void Go();
  
  void RESET(); // Stop, the motor, cancel all motion, clear buffers, zero out current segment

  void InterruptHandler(); // Stepper controller ISR - called from timer interrupt

  bool setMicrosteppingMode(uint16_t microsteps); // Set the microstepping mode for the axis and driver

  // Getters
  double getMaxVelocity_mm_s() const { return _maxVelocity_mm_s; }
  double getMinVelocity_mm_s() const { return _minVelocity_mm_s; }
  double getMaxAcceleration_mm_s2() const { return _maxAcceleration_mm_s2; }
  uint8_t getMicroStepMultiplier() const { return _microStepMultiplier_un_n; }
  uint32_t getStepsPerDisp_un_mm() const { return _stepsPerDisp_un_mm; }
  double getMaxVelocity_un_s() const { return _maxVelocity_un_s; }
  double getMinVelocity_un_s() const { return _minVelocity_un_s; }
  uint32_t getMaxStepPeriod_us() const { return _maxStepPeriod_us; }
  uint32_t getMinStepPeriod_us() const { return _minStepPeriod_us; }

  // Setters
  void setMaxVelocity_mm_s(double vel);
  void setMaxAcceleration_mm_s2(double accel);

  #ifdef STEP_AXIS_DEBUG
  void printBuff(); // Print out the motion plan (buffer)
  void printStepJournal();
  void clearStepJournal();
  #endif

  
private:
  StepperAxisConfig _config;
  
  volatile MotionSegment _motionPlan[MOTION_PLAN_BUFF_SIZE]; // The ISR will automatically execute any motion plan placed here. ROLLING BUFFER.
  volatile uint8_t _currentSegmentIX = 0; // The current (physically running) index of the rolling MotionPlan buffer.
  volatile uint8_t _nextUnplannedSegmentIX = 0; // The next available index in the MotionPlan buffer that hasn't already been scheduled. When this matches the current segment, we know it's time to stop and wait.

  /* Kinematics - derived parameters (calculated from mm-based) */
  uint32_t _stepsPerDisp_un_mm;  // Microsteps per mm (derived from mechanical params and microstepping)
  double _maxVelocity_un_s;      // Max velocity in microsteps per second
  double _minVelocity_un_s;      // Min velocity in microsteps per second
  uint32_t _maxStepPeriod_us;    // Maximum length of a step in microseconds
  uint32_t _minStepPeriod_us;    // Minimum length of a step in microseconds

  volatile int32_t _position_steps = 0; // Our position in step units
  volatile int8_t _dir_logical = 0; // Current motor direction (logical) : 1 goes towards the motor and -1 goes towards the flange
  volatile bool _stopped = true; // Indicate whether we are moving or stopped
  
  volatile bool _stopAllFlag = false; // Momentary flag; set to true to cancel all motion and clear buffers
  bool _activeHoldWhenStopped = false; // When set to true, the motor will actively hold its position when stopped.

  void updateDerivedKinematics(); // Update derived kinematic parameters from mm-based parameters

  #ifdef STEP_AXIS_DEBUG// Step journal for debugging
  volatile _stepRecord StepJournal[NUM_SEGS_RECORDED][STEPS_PER_ENTRY];
  volatile uint8_t _stepCount = 0;
  volatile int8_t _segCount = -1;
  #endif

};

#endif // AXIS_H