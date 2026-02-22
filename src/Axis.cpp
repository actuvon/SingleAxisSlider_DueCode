/* StepperAxis.cpp
 *
 * StepperAxis control class implementation
 */

#include "StepperAxis.h"

// Pin definitions (from main.cpp)
extern const int PIN_M1_NSLEEP;
extern const int PIN_M1_NEN;
extern const int PIN_M1_NRESET;
extern const int PIN_M1_M0;
extern const int PIN_M1_M1;
extern const int PIN_M1_M2;

// TODO: Make a template FastPin class. That way you can make compile-time methods of the StepperAxis class that run exactly as fast as macros, but with better organization
extern const int PIN_M1_STEP;
extern const int PIN_M1_DIR;

// Macros for direct pin manipulation (from main.cpp)
#define SET_M1_STEP_PIN_HIGH PIOC->PIO_ODSR |=  PIO_ODSR_P19
#define SET_M1_STEP_PIN_LOW  PIOC->PIO_ODSR &= ~PIO_ODSR_P19
#define SET_M1_DIR_PIN_HIGH  PIOC->PIO_ODSR |=  PIO_ODSR_P15
#define SET_M1_DIR_PIN_LOW   PIOC->PIO_ODSR &= ~PIO_ODSR_P15

#define PSR Serial.print // typing is for loosers

// ISR timing constants (from main.cpp)
#define ISR_STEP_THRESHOLD TC2->TC_CHANNEL[2].TC_RC
#define ISR_STEP_RESET_TIMER TC2->TC_CHANNEL[2].TC_CCR = TC_CCR_SWTRG
#define ISR_STEP_1us 42
#define ISR_STEP_IDLE_US 100 // Set the stepp ISR to this frequency when idling (microseconds)
#define DRV_DIR_CHG_WAIT_US 5 // When changing directions or mode, we have to wait a minimum of 650ns before taking a step.
#define DRV_MIN_PULSE_TIME_US 5 // The DRV8825 needs step pulses that are at least 1.9us long.

// StepperAxis::StepperAxis(double maxVel_mm_s, double minVel_mm_s, double maxAccel_mm_s2,
//            double dispPerRev_mm, double fullStepsPerRev, uint8_t microStepMultiplier)
//   : _maxVelocity_mm_s(maxVel_mm_s),
//     _minVelocity_mm_s(minVel_mm_s),
//     _maxAcceleration_mm_s2(maxAccel_mm_s2),
//     _dispPerRev_mm_rev(dispPerRev_mm),
//     _fullStepsPerRevolution_n_rev(fullStepsPerRev),
//     _microStepMultiplier_un_n(microStepMultiplier)
// {
//   updateDerivedKinematics();
// }

StepperAxis::StepperAxis(StepperAxisConfig cfg){
  _maxVelocity_mm_s = cfg.MaxVelocity_mm_s;
  _minVelocity_mm_s = cfg.MinVelocity_mm_s;
  _maxAcceleration_mm_s2 = cfg.MaxAcceleration_mm_s2;
  _dispPerRev_mm_rev = cfg.DispPerRev_mm_rev;
  _fullStepsPerRevolution_n_rev = cfg.FullStepsPerRevolution_n_rev;
  _microStepMultiplier_un_n = cfg.MicroStepMultiplier_un_n;

  updateDerivedKinematics();
}

// Setters
void StepperAxis::setMaxVelocity_mm_s(double vel) {
  _maxVelocity_mm_s = vel;
  updateDerivedKinematics();
}

void StepperAxis::setMaxAcceleration_mm_s2(double accel) {
  _maxAcceleration_mm_s2 = accel;
}

// Update derived kinematic parameters
void StepperAxis::updateDerivedKinematics() {
  _stepsPerDisp_un_mm = (_fullStepsPerRevolution_n_rev * _microStepMultiplier_un_n) / _dispPerRev_mm_rev;
  _maxVelocity_un_s = _maxVelocity_mm_s * _stepsPerDisp_un_mm;
  _minVelocity_un_s = _minVelocity_mm_s * _stepsPerDisp_un_mm;
  _maxStepPeriod_us = 1000000.0f / _minVelocity_un_s;
  _minStepPeriod_us = 1000000.0f / _maxVelocity_un_s;
}

// Debug printing
void StepperAxis::printBuff(){
  volatile MotionSegment *seg;

  PSR(_currentSegmentIX);
  PSR("\n");PSR(_nextUnplannedSegmentIX);
  PSR("\n");

  for(int i = 0; i < MOTION_PLAN_BUFF_SIZE; i++){
    int ix = (_currentSegmentIX + i) % MOTION_PLAN_BUFF_SIZE;

    if (ix == _nextUnplannedSegmentIX) break;

    seg = &MotionPlan[ix];

    PSR("ix ");PSR(ix);PSR(": dir=");
    PSR(seg->direction);PSR(";\t");
    PSR(seg->steps);PSR(" steps;\tv0=");
    PSR(seg->initialVelocity_un_s);PSR(" un/s;\tvf=");
    PSR(seg->targetVelocity_un_s);PSR(" un/s;\ta=");
    PSR(seg->accel_un_s2);PSR(" un/s/s\n");
  }
}

// Schedule a motion segment into the buffer
bool StepperAxis::ScheduleMotionSegment(uint32_t steps, int32_t initialVelocity_un_s, int32_t targetVelocity_un_s, int32_t accel_un_s2, int8_t direction) {
  if(steps == 0) return false;

  noInterrupts();
  // Check if buffer is full
  uint8_t nextIdx = _nextUnplannedSegmentIX;
  uint8_t afterNextIdx = (nextIdx + 1) & 0x7F;
  if(afterNextIdx == _currentSegmentIX) {
    interrupts();
    return false; // Buffer full
  }

  volatile MotionSegment* seg = &MotionPlan[nextIdx];
  seg->steps = steps;
  seg->initialVelocity_un_s = initialVelocity_un_s;
  seg->targetVelocity_un_s = targetVelocity_un_s;
  seg->accel_un_s2 = accel_un_s2;
  seg->direction = direction;

  _nextUnplannedSegmentIX = afterNextIdx;
  interrupts();

  return true;
}

// Schedule a trapezoidal move
bool StepperAxis::ScheduleTrapezoidalMove(double disp_mm, double velocity_mm_s, double accel_mm_s2) {
  if(disp_mm == 0) return false;

  int32_t steps = disp_mm * _stepsPerDisp_un_mm;

  // Determine direction
  int8_t direction = (disp_mm > 0) ? 1 : -1;

  // Make sure these are positive
  velocity_mm_s = (velocity_mm_s < 0) ? 0-velocity_mm_s : velocity_mm_s;
  accel_mm_s2 = (accel_mm_s2 < 0) ? 0-accel_mm_s2 : accel_mm_s2;

  // Convert velocity and acceleration to units/s using _stepsPerDisp_un_mm
  int32_t targetVel_un_s = (int32_t)(velocity_mm_s * _stepsPerDisp_un_mm);
  int32_t accel_un_s2 = (int32_t)(accel_mm_s2 * _stepsPerDisp_un_mm);

  // Calculate steps needed to reach target velocity from zero
  uint32_t accelSteps = (targetVel_un_s * targetVel_un_s) / (2 * accel_un_s2);
  uint32_t decelSteps = accelSteps; // Symmetric deceleration

  // Check if we have enough distance to reach full speed
  if((accelSteps + decelSteps) > abs(steps)) {
    // Triangular profile - can't reach target velocity
    accelSteps = abs(steps) / 2;
    decelSteps = abs(steps) - accelSteps;

    // Calculate actual peak velocity we'll reach
    targetVel_un_s = (int32_t)sqrt(2.0f * accel_un_s2 * accelSteps);

    // Schedule acceleration phase
    if(!ScheduleMotionSegment(accelSteps, 0, targetVel_un_s * direction, accel_un_s2 * direction, direction)) return false;

    // Schedule deceleration phase
    if(!ScheduleMotionSegment(decelSteps, targetVel_un_s * direction, 0, direction * (-accel_un_s2), direction)) return false;
  }
  else {
    // Trapezoidal profile - can reach target velocity
    uint32_t cruiseSteps = abs(steps) - accelSteps - decelSteps;

    // Schedule acceleration phase
    if(!ScheduleMotionSegment(accelSteps, 0, direction * targetVel_un_s, direction * accel_un_s2, direction)) return false;

    // Schedule cruise phase
    if(cruiseSteps > 0) {
      if(!ScheduleMotionSegment(cruiseSteps, direction * targetVel_un_s, direction * targetVel_un_s, 0, direction)) return false;
    }

    // Schedule deceleration phase
    if(!ScheduleMotionSegment(decelSteps, direction * targetVel_un_s, 0, direction * (-accel_un_s2), direction)) return false;
  }

  return true;
}

// DRV8825 control methods
void StepperAxis::setDRV_Dir(bool state){
  _DRV_dirPinState = state;
  if(state) SET_M1_DIR_PIN_HIGH;
  else SET_M1_DIR_PIN_LOW;
}

void StepperAxis::setDRV_NEn(bool state){
  _DRV_nEnPinState = state;
  digitalWrite(PIN_M1_NEN, state);
}

void StepperAxis::setDRV_NSleep(bool state){
  _DRV_nSleepPinState = state;
  digitalWrite(PIN_M1_NSLEEP, state);
}

void StepperAxis::setDRV_NReset(bool state){
  _DRV_nResetPinState = state;
  digitalWrite(PIN_M1_NRESET, state);
}

void StepperAxis::resetDriver(){
  setDRV_NReset(LOW);
  delayMicroseconds(10);
  setDRV_NReset(HIGH);
}

void StepperAxis::setDRV_M0(bool state){
  _DRV_m0PinState = state;
  digitalWrite(PIN_M1_M0, state);
}

void StepperAxis::setDRV_M1(bool state){
  _DRV_m1PinState = state;
  digitalWrite(PIN_M1_M1, state);
}

void StepperAxis::setDRV_M2(bool state){
  _DRV_m2PinState = state;
  digitalWrite(PIN_M1_M2, state);
}

bool StepperAxis::setMicrosteppingMode(uint16_t microsteps){
  uint8_t mode = 0;
  if(microsteps == 1) mode = 0;
  else if(microsteps == 2) mode = 1;
  else if(microsteps == 4) mode = 2;
  else if(microsteps == 8) mode = 3;
  else if(microsteps == 16) mode = 4;
  else if(microsteps == 32) mode = 5;
  else return false;

  setDRV_M0(mode & 0b001);
  setDRV_M1(mode & 0b010);
  setDRV_M2(mode & 0b100);

  _microStepMultiplier_un_n = microsteps;

  // Recalculate derived kinematics with new microstepping
  updateDerivedKinematics();
}

void StepperAxis::Stop(){
  _stopped = true;
  // TODO: Disable the ISR
}

void StepperAxis::Go(){
  _stopped = false;
  //TODO: Enable the ISR
}

// Stop, the motor, cancel all motion, clear buffers, zero out current segment
void StepperAxis::RESET() {
  Stop();

  for(int i = 0; i < 128; i++) {
    MotionPlan[i].steps = 0;
    MotionPlan[i].targetVelocity_un_s = 0;
    MotionPlan[i].accel_un_s2 = 0;
  }
  _currentSegmentIX = 0;
  _nextUnplannedSegmentIX = 0;
}

// Step journal debugging
void StepperAxis::printStepJournal(){
  for (int i=0; i< NUM_SEGS_RECORDED; i++){
    for (int j=0; j<STEPS_PER_ENTRY; j++){
      PSR(i);PSR(", ");PSR(j);PSR(", ");
      PSR(StepJournal[i][j].direction);PSR(", ");
      PSR(StepJournal[i][j].acc);PSR(", ");
      PSR(StepJournal[i][j].vel);PSR(", ");
      PSR(StepJournal[i][j].err, 4);PSR(", ");
      PSR(StepJournal[i][j].det, 4);PSR(", ");
      PSR(StepJournal[i][j].stepTime, 4);PSR("\n");
    }
  }
}

void StepperAxis::clearStepJournal(){
  for (int i=0; i< NUM_SEGS_RECORDED; i++){
    for (int j=0; j<STEPS_PER_ENTRY; j++){
      StepJournal[i][j].direction = 0;
      StepJournal[i][j].acc = 0;
      StepJournal[i][j].vel = 0;
      StepJournal[i][j].err = 0;
      StepJournal[i][j].det = 0;
      StepJournal[i][j].stepTime = 0;
    }
  }
  segCount = -1;
  stepCount = 0;
}

// Initialize hardware pins and configure driver
void StepperAxis::begin() {
  pinMode(PIN_M1_NSLEEP, OUTPUT);
  pinMode(PIN_M1_NEN, OUTPUT);
  pinMode(PIN_M1_NRESET, OUTPUT);
  pinMode(PIN_M1_M0, OUTPUT);
  pinMode(PIN_M1_M1, OUTPUT);
  pinMode(PIN_M1_M2, OUTPUT);
  pinMode(PIN_M1_STEP, OUTPUT);
  pinMode(PIN_M1_DIR, OUTPUT);

  setDRV_NSleep(HIGH);
  setDRV_NEn(LOW);
  setDRV_NReset(HIGH);

  setMicrosteppingMode(_microStepMultiplier_un_n);

  setDRV_Dir(_DRV_dirPinState);
  digitalWrite(PIN_M1_STEP, LOW);
  delay(1);
}

// Stepper controller ISR - the actual step generation logic
void StepperAxis::InterruptHandler() {
  static uint32_t stepsRemainingInSegment = 0;
  static uint8_t dirChgWait = 0;
  static double errorAccumulator_us = 0;
  static double accel_un_s2 = 0;
  static double currentVelocity_un_s = 0;
  
  /* stepPhase
  0 - Skip if we are still have steps left in the current segment
      Load next segment, or sleep;
      Determine if the direction is changing. If so, set dirChgWait to its value. Otherwise, set it to zero.
  1 - Wait for the direction change timer, then Set step pin high.
  2 - Wait until microsSinceLastStep is DRV_MIN_PULSE_TIME_US+dirChgWait, then Set step pin low.
  3 - Kinematic calculations to determine the step delay timing.
      Wait until the step delay is done, then reset the stepPhase to start the next step.
  */
  static uint8_t stepPhase = 0;
  static bool waitFlag = false;

  static volatile MotionSegment* currentSeg = nullptr;

  TC2->TC_CHANNEL[2].TC_SR; // Read and clear status register

  STEP_ISR_TOP:

  // Check for STOP_ALL flag
  if(stopAllFlag) {
    stepsRemainingInSegment = 0;
    stopAllFlag = false;
    stepPhase = 0;
    _currentSegmentIX = _nextUnplannedSegmentIX;
  }

  if (stepPhase == 0) { // Load the next motion segment
    if(stepsRemainingInSegment == 0){ // This SHOULD always be true if we're here anyway
      uint8_t currentIdx = _currentSegmentIX;
      uint8_t nextUnplannedIdx = _nextUnplannedSegmentIX;
      dirChgWait = 0;
      errorAccumulator_us = 0;

      if(currentIdx != nextUnplannedIdx){
        currentSeg = &MotionPlan[currentIdx];

        if(currentSeg->steps > 0){
          Go();

          _currentSegmentIX = (currentIdx + 1) & 0x7F; // Bitwise rollover

          stepsRemainingInSegment = currentSeg->steps;
          Dir_logical = currentSeg->direction;
          accel_un_s2 = (double)currentSeg->accel_un_s2;
          currentVelocity_un_s = (double)currentSeg->initialVelocity_un_s;

          bool stepDir = (Dir_logical > 0);
          if( stepDir != getDRV_Dir() ){
            setDRV_Dir(stepDir);
            dirChgWait = DRV_DIR_CHG_WAIT_US;
          }
          else dirChgWait = 0;

          stepPhase++;
        }
        else {
          Stop();
          ISR_STEP_THRESHOLD = ISR_STEP_1us * ISR_STEP_IDLE_US;
          ISR_STEP_RESET_TIMER;
        }
      }
      else {
        Stop();
        ISR_STEP_THRESHOLD = ISR_STEP_1us * ISR_STEP_IDLE_US;
        ISR_STEP_RESET_TIMER;
      }
    }
    else stepPhase++; // It shouldn't even be possible for us to get here

    waitFlag = false;
  }

  /****** Wait for the direction change timer, then Set step pin high ******/
  if (stepPhase == 1) {
    if(!waitFlag && dirChgWait > 0){
      ISR_STEP_THRESHOLD = ISR_STEP_1us * dirChgWait;  // Change the interrupt timing to come back after the direction change wait is done (if needed)
      ISR_STEP_RESET_TIMER;
      waitFlag = true;
      return;
    }
    else { // If we have already waited OR if dirChgWait is zero, we can move on
      //SET_M1_STEP_PIN_HIGH;
      StepperDriver::StepPin::
      waitFlag = false;
      stepPhase++;
    }
  }

  /****** Wait; keeping the pulse HIGH for DRV_MIN_PULSE_TIME_US, then Set step pin low ******/
  if (stepPhase == 2) {
    if(!waitFlag){
      ISR_STEP_THRESHOLD = ISR_STEP_1us * DRV_MIN_PULSE_TIME_US;
      ISR_STEP_RESET_TIMER;
      waitFlag = true;
      return;
    }
    else {
      SET_M1_STEP_PIN_LOW;

      stepsRemainingInSegment--;
      Position_steps += Dir_logical;

      waitFlag = false;
      stepPhase++;
    }
  }

  /****** Kinematic calculations to determine the idle time for the current step, and wait. ******/
  if (stepPhase == 3){
    if(!waitFlag){
      // Preemptively setting the ISR return time based on our current velocity.
      // Later, we will change this to the result of the calculation.
      ISR_STEP_THRESHOLD = ISR_STEP_1us * getMinStepPeriod_us(); // We should make sure we have at least enough time for the velocity calc.
      currentVelocity_un_s = ( (abs(currentVelocity_un_s) < getMinVelocity_un_s()) ? getMinVelocity_un_s() : abs(currentVelocity_un_s) ) * Dir_logical;
      ISR_STEP_THRESHOLD = ISR_STEP_1us * ((1000000.0f / abs(currentVelocity_un_s)) - DRV_MIN_PULSE_TIME_US);
      waitFlag = true;

      double targetMicros = 0;
      uint32_t microsUntilNextStep = 0;

      /* This is based off the whole s = v0*t + 1/2*a*t^2 thing; solving it with the quadratic formula to determine step time. */
      double discriminant = currentVelocity_un_s * currentVelocity_un_s + 2 * accel_un_s2 * (double)Dir_logical;

      double oldVelocity_un_s = currentVelocity_un_s;

      /* If the discriminant is negative, that means we have slowed down too quickly, and should finish the segment at minimum speed. */
      if (discriminant < 0){
        microsUntilNextStep = getMaxStepPeriod_us();
        currentVelocity_un_s = (double)Dir_logical * getMinVelocity_un_s();
        errorAccumulator_us = 0;
      }
      else {
        if(accel_un_s2 != 0){
          /* WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING */
          // WARNING: The square root function here can take longer than the amount of time that we actually have to play here, which can screw everything up at high speeds.
          currentVelocity_un_s = sqrt(discriminant); // We actually need to use the theoretical velocity that we *would* get to if this was a continuous operation, which ends up being the root of the discriminant. Confirm with vf^2 = v0^2 + 2*a*s
          /* The ± sign to solve the quadratic follows the current step direction. Not that this really looks like the quadratic formula anymore... but it was once... */
          /* WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING */
          targetMicros = 1000000.0f * ( currentVelocity_un_s * (double)Dir_logical - oldVelocity_un_s) / accel_un_s2;
        }
        else {
          targetMicros = 1000000.0f / abs(currentSeg->initialVelocity_un_s);
          currentVelocity_un_s = currentSeg->initialVelocity_un_s;
        }

        if(targetMicros > (double)getMaxStepPeriod_us()) {
          targetMicros = (double)getMaxStepPeriod_us();
          currentVelocity_un_s = (double)Dir_logical * getMinVelocity_un_s();
        }
        if(targetMicros < (double)getMinStepPeriod_us()) {
          targetMicros = (double)getMinStepPeriod_us();
          currentVelocity_un_s = (double)Dir_logical * getMaxVelocity_un_s();
        }

        microsUntilNextStep = (uint32_t)targetMicros;

        /* We can only wait for a finite number of microseconds. At high speeds, the rounding errors
           can result in zero acceleration/deceleration, so we need to keep track of those rounding errors,
           accumulating them and then reclaiming them when they get big enough. */
        errorAccumulator_us += targetMicros - (double)microsUntilNextStep;

        if(errorAccumulator_us >= 0.5f) {
          microsUntilNextStep += 1;
          errorAccumulator_us -= 1.0f;
        }
        else if(errorAccumulator_us < -0.5f){
          microsUntilNextStep -= 1;
          errorAccumulator_us += 1.0f;
        }
      }

      // Record the step plan to the journal for debugging purposes
      // if(Axis1.segCount < NUM_SEGS_RECORDED) {
      //   bool record = Axis1.stepCount < (STEPS_PER_ENTRY / 2); // Record the first few steps in the segment
      //   record = record | ( stepsRemainingInSegment < (STEPS_PER_ENTRY / 2) ); // Record the last few steps in the segment
      //   record = record & (Axis1.stepCount < STEPS_PER_ENTRY);

      //   if(record){
      //     Axis1.StepJournal[Axis1.segCount][Axis1.stepCount].direction = Axis1.Dir_logical;
      //     Axis1.StepJournal[Axis1.segCount][Axis1.stepCount].acc = accel_un_s2;
      //     Axis1.StepJournal[Axis1.segCount][Axis1.stepCount].vel = currentVelocity_un_s;
      //     Axis1.StepJournal[Axis1.segCount][Axis1.stepCount].err = errorAccumulator_us;
      //     Axis1.StepJournal[Axis1.segCount][Axis1.stepCount].det = discriminant;
      //     Axis1.StepJournal[Axis1.segCount][Axis1.stepCount].stepTime = targetMicros;

      //     Axis1.stepCount++;
      //   }
      // }

      // Now we know how long we ACTUALLY want to wait for, so let's set the interrupt timing correctly.
      ISR_STEP_THRESHOLD = ISR_STEP_1us * (microsUntilNextStep - DRV_MIN_PULSE_TIME_US);
      ISR_STEP_RESET_TIMER; // If this ISR took longer than it was supposed to, we end up needing this
      waitFlag = true;
      return;
    }
    else {
      waitFlag = false;
      stepPhase = (stepsRemainingInSegment == 0) ? 0 : 1;

      ISR_STEP_THRESHOLD = ISR_STEP_1us * ISR_STEP_IDLE_US;
      ISR_STEP_RESET_TIMER;
      goto STEP_ISR_TOP;
    }
  }
}
