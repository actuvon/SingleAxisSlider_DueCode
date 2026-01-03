/* SingleAxisSlider.ino

  This program is intended to run the main microcontroller for the SingleAxisSlider project.
  The main microcontroller is an Arduino Due.
  The Arduino Due controlls a stepper motor using a DRV8825 stepper driver.

  Current version:  v0
  Version date:     2025-11-15

  2025-11-15 [v0]
    Putting in the program description and getting some basics set up to test
    the motor....
*/

#include <Arduino.h>
#include <SerialConsole.h>

// Forward declarations
void Setup_Timer_StepperScheduler();
void Setup_Timer_KernelScheduler();
void Setup_Timer_FastMicros();
uint32_t micros_fast();
void M1_SetDir(bool dir);
void M1_ChangeDir();
void cmd_SetHome();
void cmd_Pos();
void cmd_MoveRel();
void cmd_MoveAbs();
void cmd_Stop();
void cmd_Debug();
void cmd_Seg();

const int PIN_M1_NSLEEP = 49; // C14
const int PIN_M1_NEN = 46;    // C17
const int PIN_M1_NRESET = 51; // C12
const int PIN_M1_NFAULT = 47; // C16

// Microstepping options. Mode2 is the MSB. Zero is full stepping. 5, 6, or 7 is 1/32 microstepping.
const int PIN_M1_M0 = 52; // B21
const int PIN_M1_M1 = 50; // C13
const int PIN_M1_M2 = 53; // B14

// TODO: Make a template FastPin class. That way you can make compile-time methods of the Axis class that run exactly as fast as macros, but with better organization 
const int PIN_M1_STEP = 44; // C19
const int PIN_M1_DIR = 48;  // C15
#define SET_M1_STEP_PIN_HIGH PIOC->PIO_ODSR |=  PIO_ODSR_P19
#define SET_M1_STEP_PIN_LOW  PIOC->PIO_ODSR &= ~PIO_ODSR_P19
#define SET_M1_DIR_PIN_HIGH  PIOC->PIO_ODSR |=  PIO_ODSR_P15
#define SET_M1_DIR_PIN_LOW   PIOC->PIO_ODSR &= ~PIO_ODSR_P15

#define SET_LED_PIN_HIGH PIOB->PIO_ODSR |=  PIO_ODSR_P27
#define SET_LED_PIN_LOW  PIOB->PIO_ODSR &= ~PIO_ODSR_P27

#define ISR_STEP TC8_Handler
#define ISR_TICK TC3_Handler

#define ISR_STEP_THRESHOLD TC2->TC_CHANNEL[2].TC_RC
#define ISR_STEP_RESET_TIMER TC2->TC_CHANNEL[2].TC_CCR = TC_CCR_SWTRG
#define ISR_STEP_1us 42

#define PSR Serial.print

#define MOTION_PLAN_BUFF_SIZE 128 // DO NOT CHANGE THIS FROM 128 YET. There is bitwise rollover logic that currently depends on this being 128

SerialConsole console(
    ([]() {
        SerialConsoleConfig cfg = PuttyMode();
        cfg.scanPeriod_ms = 100;
        cfg.numCommands = 15;
        cfg.maxNumArgs = 10;
        return cfg;
    })()
);

// No direction changes allowed inside a single motion segment
struct MotionSegment {
    int8_t direction = 0;            // positive towards the motor, negative towards the flange
    uint32_t steps = 0;              // Number of steps in the segment
    int32_t initialVelocity_un_s = 0;// Start at this velocity
    int32_t targetVelocity_un_s = 0; // Try to get to this velocity (microsteps per second) and stay there. Positive towards the motor.
    int32_t accel_un_s2 = 0;         // Acceleration rate to work towards (in units of microsteps per second squared). Positive towards the motor.
};

#define STEPS_PER_ENTRY 20
#define NUM_SEGS_RECORDED 5
struct StepRecord {
  int8_t direction = 0;
  double acc;
  double vel;
  double err;
  double det;
  double stepTime = 0;
};
volatile StepRecord StepJournal[NUM_SEGS_RECORDED][STEPS_PER_ENTRY];
volatile uint8_t stepCount = 0;
volatile int8_t segCount = -1;

void printStepJournal(){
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

void clearStepJournal(){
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

/* 
TODO:
  - Make the motion plan buffer more of a 'private queue' by hiding the internals, and providing 'push' and 'pop' accessors.
    If the queue is empty, we pop a nullptr to indicate that the motion plan is empty. If the queue is full, the push function returns false.
    If the queue is not full, the push function returns a pointer to the segment that was just pushed, which will now be the last planned segment.
*/
struct Axis {
  int Position_steps = 0; // Our position in step units - assuming that we NEVER change our microstepping settings during runtime
  volatile int8_t Dir_logical = 0; // Current motor direction (logical) : 1 goes towards the motor and -1 goes towards the flange

  bool Stopped = true; // Indicate whether we are moving or stopped
  bool ActiveHoldWhenStopped = false; // When set to true, the motor will actively hold its position when stopped.
  uint32_t StepPeriod_us = (uint32_t)-1; // Step period (us), effectively our current velocity (time between motor steps)

  volatile bool stopAllFlag = false; // Set to true to cancel all motion and clear buffers

  volatile MotionSegment MotionPlan[MOTION_PLAN_BUFF_SIZE]; // The ISR will automatically execute any motion plan placed here. ROLLING BUFFER.
  volatile uint8_t _currentSegmentIX = 0; // The current (physically running) index of the rolling MotionPlan buffer.
  volatile uint8_t _nextUnplannedSegmentIX = 0; // The next available index in the MotionPlan buffer that hasn't already been scheduled. When this matches the current segment, we know it's time to stop and wait.

  /* Kinematics - mm-based parameters (user-facing) */
  double _maxVelocity_mm_s;
  double _minVelocity_mm_s;
  double _maxAcceleration_mm_s2;
  double _dispPerRev_mm_rev;
  double _fullStepsPerRevolution_n_rev;
  uint8_t _microStepMultiplier_un_n;

  /* Kinematics - derived parameters (calculated from mm-based) */
  uint32_t StepsPerDisp_un_mm;      // Microsteps per mm (derived from mechanical params and microstepping)
  double _maxVelocity_un_s;
  double _minVelocity_un_s;
  uint32_t _maxStepPeriod_us;
  uint32_t _minStepPeriod_us;

  // Constructor - takes mm-based kinematic parameters
  Axis(double maxVel_mm_s, double minVel_mm_s, double maxAccel_mm_s2,
       double dispPerRev_mm, double fullStepsPerRev, uint8_t microStepMultiplier)
    : _maxVelocity_mm_s(maxVel_mm_s),
      _minVelocity_mm_s(minVel_mm_s),
      _maxAcceleration_mm_s2(maxAccel_mm_s2),
      _dispPerRev_mm_rev(dispPerRev_mm),
      _fullStepsPerRevolution_n_rev(fullStepsPerRev),
      _microStepMultiplier_un_n(microStepMultiplier)
  {
    updateDerivedKinematics();
  }

  // Update derived kinematic parameters from mm-based parameters
  // Call this after changing microstepping mode
  void updateDerivedKinematics() {
    StepsPerDisp_un_mm = (_fullStepsPerRevolution_n_rev * _microStepMultiplier_un_n) / _dispPerRev_mm_rev;
    _maxVelocity_un_s = _maxVelocity_mm_s * StepsPerDisp_un_mm;
    _minVelocity_un_s = _minVelocity_mm_s * StepsPerDisp_un_mm;
    _maxStepPeriod_us = 1000000.0f / _minVelocity_un_s;
    _minStepPeriod_us = 1000000.0f / _maxVelocity_un_s;
  }

  void printBuff(){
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
  // Returns true if successful, false if buffer is full
  // Rule: No direction changes within a segment, constant acceleration
  bool ScheduleMotionSegment(uint32_t steps, int32_t initialVelocity_un_s, int32_t targetVelocity_un_s, int32_t accel_un_s2, int8_t direction) {
    if(steps == 0) return false;

    // Serial.print("Scheduling ");
    // if(direction < 0) Serial.print("-");
    // Serial.print(steps);
    // Serial.print(" steps at initial velocity ");
    // Serial.print(initialVelocity_un_s);
    // Serial.print(" un/s and target velocity ");
    // Serial.print(targetVelocity_un_s);
    // Serial.print(" un/s and acceleration ");
    // Serial.print(accel_un_s2);
    // Serial.println(" un/s^2");

    noInterrupts();
    // Check if buffer is full
    uint8_t nextIdx = _nextUnplannedSegmentIX;
    uint8_t afterNextIdx = (nextIdx + 1) & 0x7F;
    if(afterNextIdx == _currentSegmentIX) {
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

  // Schedule a trapezoidal move with proper accel/cruise/decel phases
  // Distance in mm (signed), velocity in mm/s, acceleration in mm/s^2
  bool ScheduleTrapezoidalMove(double disp_mm, double velocity_mm_s, double accel_mm_s2) {
    if(disp_mm == 0) return false;

    int32_t steps = disp_mm * StepsPerDisp_un_mm;

    // Determine direction
    int8_t direction = (disp_mm > 0) ? 1 : -1;

    // Make sure these are positive
    velocity_mm_s = (velocity_mm_s < 0) ? 0-velocity_mm_s : velocity_mm_s;
    accel_mm_s2 = (accel_mm_s2 < 0) ? 0-accel_mm_s2 : accel_mm_s2;

    // Convert velocity and acceleration to units/s using StepsPerDisp_un_mm
    int32_t targetVel_un_s = (int32_t)(velocity_mm_s * StepsPerDisp_un_mm);
    int32_t accel_un_s2 = (int32_t)(accel_mm_s2 * StepsPerDisp_un_mm);

    // Calculate steps needed to reach target velocity from zero
    // Using v^2 = v0^2 + 2*a*s, solving for s: s = (v^2 - v0^2) / (2*a)
    // Starting from rest (v0 = 0): s = v^2 / (2*a)
    uint32_t accelSteps = (targetVel_un_s * targetVel_un_s) / (2 * accel_un_s2);
    uint32_t decelSteps = accelSteps; // Symmetric deceleration

    // Check if we have enough distance to reach full speed
    if((accelSteps + decelSteps) > abs(steps)) {
      // Triangular profile - can't reach target velocity
      // Split distance evenly between accel and decel
      accelSteps = abs(steps) / 2;
      decelSteps = abs(steps) - accelSteps;

      // Calculate actual peak velocity we'll reach: v^2 = 2*a*s
      targetVel_un_s = (int32_t)sqrt(2.0f * accel_un_s2 * accelSteps);

      // Schedule acceleration phase (accel from 0 to targetVel)
      if(!ScheduleMotionSegment(accelSteps, 0, targetVel_un_s * direction, accel_un_s2 * direction, direction)) return false;

      // Schedule deceleration phase (decel from targetVel back to 0)
      // Target velocity should be 0 but acceleration should match the deceleration needed
      if(!ScheduleMotionSegment(decelSteps, targetVel_un_s * direction, 0, direction * (-accel_un_s2), direction)) return false;
    }
    else {
      // Trapezoidal profile - can reach target velocity
      uint32_t cruiseSteps = abs(steps) - accelSteps - decelSteps;

      // Schedule acceleration phase (accel from 0 to targetVel)
      if(!ScheduleMotionSegment(accelSteps, 0, direction * targetVel_un_s, direction * accel_un_s2, direction)) return false;

      // Schedule cruise phase (constant velocity, zero acceleration)
      if(cruiseSteps > 0) {
        if(!ScheduleMotionSegment(cruiseSteps, direction * targetVel_un_s, direction * targetVel_un_s, 0, direction)) return false;
      }

      // Schedule deceleration phase (decel from targetVel back to 0)
      // Target velocity should be 0 but acceleration should match the deceleration needed
      if(!ScheduleMotionSegment(decelSteps, direction * targetVel_un_s, 0, direction * (-accel_un_s2), direction)) return false;
    }

    return true;
  }

  /* DRV8825 Stepper Driver Controls (Pin state variables) */
  bool DRV_Dir = 1; // DIR 1 goes towards the motor and DIR 0 goes towards the flange bearing
  bool DRV_NEn = 1; // 0 to enable, 1 to disable
  bool DRV_NSleep = 0; // 0 to sleep, 1 to wake
  bool DRV_NReset = 1; // 0 to reset, 1 for normal operation
  bool DRV_M0 = 1; // Microstepping options. Mode2 is the MSB. Zero is full stepping. 5, 6, or 7 is 1/32 microstepping.
  bool DRV_M1 = 1; // Set all to 0 for no microstepping
  bool DRV_M2 = 1; // Set all to 1 for 1/32 microstepping

  // Direction control
  inline void setDRV_Dir(bool state){
    DRV_Dir = state;
    if(state) SET_M1_DIR_PIN_HIGH;
    else SET_M1_DIR_PIN_LOW;
  }
  inline bool getDRV_Dir(){ return DRV_Dir; }

  // Enable/Disable motor (active LOW)
  inline void setDRV_NEn(bool state){
    DRV_NEn = state;
    digitalWrite(PIN_M1_NEN, state);
  }
  inline bool getDRV_NEn(){ return DRV_NEn; }
  inline void enableMotor(){ setDRV_NEn(LOW); }
  inline void disableMotor(){ setDRV_NEn(HIGH); }

  // Sleep control (active LOW)
  inline void setDRV_NSleep(bool state){
    DRV_NSleep = state;
    digitalWrite(PIN_M1_NSLEEP, state);
  }
  inline bool getDRV_NSleep(){ return DRV_NSleep; }
  inline void wakeMotor(){ setDRV_NSleep(HIGH); }
  inline void sleepMotor(){ setDRV_NSleep(LOW); }

  // Reset control (active LOW)
  inline void setDRV_NReset(bool state){
    DRV_NReset = state;
    digitalWrite(PIN_M1_NRESET, state);
  }
  inline bool getDRV_NReset(){ return DRV_NReset; }
  inline void resetDriver(){ setDRV_NReset(LOW); delayMicroseconds(10); setDRV_NReset(HIGH); }

  // Microstepping mode control
  inline void setDRV_M0(bool state){
    DRV_M0 = state;
    digitalWrite(PIN_M1_M0, state);
  }
  inline bool getDRV_M0(){ return DRV_M0; }

  inline void setDRV_M1(bool state){
    DRV_M1 = state;
    digitalWrite(PIN_M1_M1, state);
  }
  inline bool getDRV_M1(){ return DRV_M1; }

  inline void setDRV_M2(bool state){
    DRV_M2 = state;
    digitalWrite(PIN_M1_M2, state);
  }
  inline bool getDRV_M2(){ return DRV_M2; }

  // Set microstepping by denominator: 1=full, 2=1/2, 4=1/4, 8=1/8, 16=1/16, 32=1/32
  inline void setMicrosteppingMode(uint8_t denominator){
    uint8_t mode = 0;
    if(denominator == 1) mode = 0;
    else if(denominator == 2) mode = 1;
    else if(denominator == 4) mode = 2;
    else if(denominator == 8) mode = 3;
    else if(denominator == 16) mode = 4;
    else mode = 5; // 32 or anything else

    setDRV_M0(mode & 0b001);
    setDRV_M1(mode & 0b010);
    setDRV_M2(mode & 0b100);

    _microStepMultiplier_un_n = denominator;

    // Recalculate derived kinematics with new microstepping
    updateDerivedKinematics();
  }

  inline void Stop(){ // Don't put sleep or disable stuff in here. The ISR needs to run fast.
    Stopped = true;
  }
  inline void Go(){ // Don't put sleep or disable stuff in here. The ISR needs to run fast.
    Stopped = false;
  }

  // Cancel all motion, clear buffers, zero out current segment
  void STOP_ALL() {
    // Zero out all segments in the buffer
    for(int i = 0; i < 128; i++) {
      MotionPlan[i].steps = 0;
      MotionPlan[i].targetVelocity_un_s = 0;
      MotionPlan[i].accel_un_s2 = 0;
    }

    // Clear all scheduled segments by syncing the indices
    _nextUnplannedSegmentIX = _currentSegmentIX;

    // Set flag for ISR to zero out remaining steps in current segment
    stopAllFlag = true;
  }

  // Initialize hardware pins and configure driver
  void begin() {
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

    setDRV_Dir(DRV_Dir);
    digitalWrite(PIN_M1_STEP, LOW);
    delay(1);
  }
};

// Instantiate Axis1 with kinematic parameters:
// maxVel=80 mm/s, minVel=0.01 mm/s, maxAccel=150 mm/s^2
// dispPerRev=8mm, fullStepsPerRev=200, microstepping=16
Axis Axis1(80.0f, 0.01f, 150.0f, 8.0f, 200.0f, 8);

void setup() {
  Serial.begin(115200);
  delay(10);
  Serial.println("Serial online");

  Setup_Timer_StepperScheduler(); // you can comment this out and use the "go" command instead if you want to queue some commands then inspect the buffer
  //Setup_Timer_KernelScheduler(); // we are using a non-deterministic millis() timer for now, which is built-in to the SerialConsole object

  pinMode(LED_BUILTIN, OUTPUT);

  Axis1.begin();

  console.AddCommand("setHome", cmd_SetHome, "Set the step count to zero at the current location.");
  console.AddCommand("pos", cmd_Pos, "Print current position in mm and steps");
  console.AddCommand("mr", cmd_MoveRel, "Move relative distance in mm. Usage: moveRel <distance_mm> [velocity_mm_s] [accel_mm_s2]");
  console.AddCommand("ma", cmd_MoveAbs, "Move to absolute position in mm. Usage: moveAbs <position_mm> [velocity_mm_s] [accel_mm_s2]");
  console.AddCommand("stop", cmd_Stop, "Emergency stop - cancel all motion and clear buffers");
  console.AddCommand("debug", cmd_Debug, "Print motion buffer state");

  console.AddCommand("seg", cmd_Seg, "Schedule a motion segement directly.\nUseage: seg <steps> <init un/s> <final un/s> <acc un/s^2> <dir>");
  console.AddCommand("go", Setup_Timer_StepperScheduler);
  console.AddCommand("pb", []() { Axis1.printBuff(); }, "Print buffer");
  console.AddCommand("sj", printStepJournal, "Print step journal");
  console.AddCommand("cj", clearStepJournal, "Clear step journal");
}

void loop() {
  console.Listen(); // Builtin millis() timer set to 10Hz
}

void cmd_Seg(){
  uint32_t steps = (uint32_t)atol(console.Arguments[1]);
  int32_t v0 = (int32_t)atol(console.Arguments[2]);
  int32_t vf = (int32_t)atol(console.Arguments[3]);
  int32_t acc = (int32_t)atol(console.Arguments[4]);
  int8_t dir = (int8_t)atol(console.Arguments[5]);

  Axis1.ScheduleMotionSegment(steps, v0, vf, acc, dir);
}

void cmd_SetHome(){
  Axis1.Position_steps = 0;
  Serial.println("Home position set");
}

void cmd_Pos(){
  double position_mm = (double)Axis1.Position_steps / Axis1.StepsPerDisp_un_mm;
  Serial.print("Position: ");
  Serial.print(position_mm);
  Serial.print(" mm (");
  Serial.print(Axis1.Position_steps);
  Serial.println(" steps)");
}

// Helper function to parse optional velocity and acceleration parameters
// Returns true if successful, false if there was an error
bool parseVelAccelParams(double& velocity_mm_s, double& accel_mm_s2) {
  // Parse optional velocity parameter (default to max velocity)
  velocity_mm_s = Axis1._maxVelocity_mm_s;
  if(console.ArgCount >= 3){
    velocity_mm_s = atof(console.Arguments[2]);
    if(velocity_mm_s <= 0) velocity_mm_s = 0 - velocity_mm_s;
    if(velocity_mm_s > Axis1._maxVelocity_mm_s){
      Serial.print("Warning: velocity clamped to max (");
      Serial.print(Axis1._maxVelocity_mm_s);
      Serial.println(" mm/s)");
      velocity_mm_s = Axis1._maxVelocity_mm_s;
    }
  }

  // Parse optional acceleration parameter (default to max acceleration)
  accel_mm_s2 = Axis1._maxAcceleration_mm_s2;
  if(console.ArgCount >= 4){
    accel_mm_s2 = atof(console.Arguments[3]);
    if(accel_mm_s2 <= 0) accel_mm_s2 = 0 - accel_mm_s2;
    if(accel_mm_s2 > Axis1._maxAcceleration_mm_s2){
      Serial.print("Warning: acceleration clamped to max (");
      Serial.print(Axis1._maxAcceleration_mm_s2);
      Serial.println(" mm/s^2)");
      accel_mm_s2 = Axis1._maxAcceleration_mm_s2;
    }
  }

  return true;
}

void cmd_MoveRel(){
  if(console.ArgCount < 2){
    Serial.println("Error: requires at least 1 argument (distance in mm)");
    Serial.println("Usage: moveRel <distance_mm> [velocity_mm_s] [accel_mm_s2]");
    return;
  }

  double distance_mm = atof(console.Arguments[1]);

  // Parse velocity and acceleration parameters
  double velocity_mm_s, accel_mm_s2;
  if(!parseVelAccelParams(velocity_mm_s, accel_mm_s2)) return;

  bool success = Axis1.ScheduleTrapezoidalMove(distance_mm, velocity_mm_s, accel_mm_s2);

  Serial.print("Moving ");
  Serial.print(distance_mm);
  Serial.print(" mm (");
  Serial.print(distance_mm * Axis1.StepsPerDisp_un_mm);
  Serial.print(" steps) @ ");
  Serial.print(velocity_mm_s);
  Serial.print(" mm/s, ");
  Serial.print(accel_mm_s2);
  Serial.println(" mm/s^2");

  //Axis1.printBuff();
  
  if(!success) {
    Serial.println("Error: motion buffer full");
  }
}

void cmd_MoveAbs(){
  if(console.ArgCount < 2){
    Serial.println("Error: requires at least 1 argument (position in mm)");
    Serial.println("Usage: moveAbs <position_mm> [velocity_mm_s] [accel_mm_s2]");
    return;
  }

  double target_position_mm = atof(console.Arguments[1]);

  // Calculate current position in mm
  double current_position_mm = (double)Axis1.Position_steps / Axis1.StepsPerDisp_un_mm;

  // Calculate the relative distance needed
  double distance_mm = target_position_mm - current_position_mm;

  // Parse velocity and acceleration parameters
  double velocity_mm_s, accel_mm_s2;
  if(!parseVelAccelParams(velocity_mm_s, accel_mm_s2)) return;

  // Schedule the move
  bool success = Axis1.ScheduleTrapezoidalMove(distance_mm, velocity_mm_s, accel_mm_s2);

  if(success){
    Serial.print("Moving to ");
    Serial.print(target_position_mm);
    Serial.print(" mm (");
    Serial.print(distance_mm * Axis1.StepsPerDisp_un_mm);
    Serial.print(" steps) @ ");
    Serial.print(velocity_mm_s);
    Serial.print(" mm/s, ");
    Serial.print(accel_mm_s2);
    Serial.println(" mm/s^2");
  }
  else {
    Serial.println("Error: motion buffer full");
  }
}

void cmd_Stop(){
  Axis1.STOP_ALL();
  Serial.println("STOPPED - all motion canceled, buffers cleared");
}

void cmd_Debug(){
  Serial.print("Current segment IX: ");
  Serial.println(Axis1._currentSegmentIX);
  Serial.print("Next unplanned IX: ");
  Serial.println(Axis1._nextUnplannedSegmentIX);
  Serial.print("Stopped: ");
  Serial.println(Axis1.Stopped);

  // Print first few segments
  for(int i = 0; i < 5; i++){
    Serial.print("Seg[");
    Serial.print(i);
    Serial.print("]: steps=");
    Serial.print(Axis1.MotionPlan[i].steps);
    Serial.print(" vel=");
    Serial.print(Axis1.MotionPlan[i].targetVelocity_un_s);
    Serial.print(" accel=");
    Serial.println(Axis1.MotionPlan[i].accel_un_s2);
  }
}

void Setup_Timer_StepperScheduler() {
  PMC->PMC_PCER1 |= PMC_PCER1_PID35;                      // TC8 power ON : Timer Counter 2 channel 2 IS TC8 - see page 38
  TC2->TC_CHANNEL[2].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK1  // MCK/2 = 42 M Hz, clk on rising edge
                            | TC_CMR_WAVE                 // Waveform mode
                            | TC_CMR_WAVSEL_UP_RC;        // UP mode with automatic trigger on RC Compare
  TC2->TC_CHANNEL[2].TC_RC = 42;  //<*********************  Frequency = (Mck/2)/TC_RC  Hz
  TC2->TC_CHANNEL[2].TC_IER = TC_IER_CPCS;                // Interrupt on RC compare match
  NVIC_EnableIRQ(TC8_IRQn);
  TC2->TC_CHANNEL[2].TC_CCR = TC_CCR_SWTRG | TC_CCR_CLKEN; // Software trigger TC2 counter and enable
}

void Setup_Timer_KernelScheduler() {
  // TC1 channel 0 -> TC3_IRQn
  PMC->PMC_PCER0 |= PMC_PCER0_PID30; // enable TC1
  TC1->TC_CHANNEL[0].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK3  //Timer clock 3 = MCK/32 = 84MHz / 32 = 2.625MHz
                            | TC_CMR_WAVE
                            | TC_CMR_WAVSEL_UP_RC;
  TC1->TC_CHANNEL[0].TC_RC = 2625; // 2.625 MHz / 2625 = 1000 Hz
  TC1->TC_CHANNEL[0].TC_IER = TC_IER_CPCS;
  NVIC_SetPriority(TC3_IRQn, 5); // Lower than stepper but higher than normal code
  NVIC_EnableIRQ(TC3_IRQn);
  TC1->TC_CHANNEL[0].TC_CCR = TC_CCR_SWTRG | TC_CCR_CLKEN;
}

void Setup_Timer_FastMicros(){
  PMC->PMC_PCER0 |= PMC_PCER0_PID30;
  TC1->TC_CHANNEL[1].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK1 | TC_CMR_WAVE;
  TC1->TC_CHANNEL[1].TC_CCR = TC_CCR_CLKEN | TC_CCR_SWTRG; // free-running
}

uint32_t micros_fast(){
  return TC1->TC_CHANNEL[1].TC_CV; // read current timer count
}

#define ISR_STEP_IDLE_US 10 // Set the stepp ISR to this when idling (microseconds)
#define DRV_DIR_CHG_WAIT_US 5 // When changing directions or mode, we have to wait a minimum of 650ns before taking a step.
#define DRV_MIN_PULSE_TIME_US 5 // The DRV8825 needs step pulses that are at least 1.9us long.
void ISR_STEP() {
  static uint32_t stepsRemainingInSegment = 0;
  static uint8_t dirChgWait = 0; // This gets set to DRV_DIR_CHG_WAIT_US when needed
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
  static bool waitFlag = false; // This will help us to see if a WAIT has already been done. We wait by setting the interrupt timer to our wait time, setting this flag, returning, and waiting for the interrupt to come back, then clearing this flag.

  static volatile MotionSegment* currentSeg = nullptr;

  TC2->TC_CHANNEL[2].TC_SR; // Read and clear status register

  STEP_ISR_TOP:

  // Check for STOP_ALL flag - just zero out remaining steps
  if(Axis1.stopAllFlag) {
    stepsRemainingInSegment = 0;
    Axis1.stopAllFlag = false;
    stepPhase = 0;
    Axis1._currentSegmentIX = Axis1._nextUnplannedSegmentIX;
  }

  if (stepPhase == 0) { // Load the next motion segment
    if(stepsRemainingInSegment == 0){ // This SHOULD always be true if we're here anyway
      uint8_t currentIdx = Axis1._currentSegmentIX;
      uint8_t nextUnplannedIdx = Axis1._nextUnplannedSegmentIX;
      dirChgWait = 0;
      errorAccumulator_us = 0;

      if(currentIdx != nextUnplannedIdx){ // We have a segment to load.
        currentSeg = &Axis1.MotionPlan[currentIdx];

        if(currentSeg->steps > 0){ // The segment is real, not fake
          Axis1.Go();

          // Bitwise rollover
          Axis1._currentSegmentIX = (currentIdx + 1) & 0x7F;

          // Load motion settings from segment
          stepsRemainingInSegment = currentSeg->steps;
          Axis1.Dir_logical = currentSeg->direction;
          accel_un_s2 = (double)currentSeg->accel_un_s2;
          currentVelocity_un_s = (double)currentSeg->initialVelocity_un_s;

          bool stepDir = (Axis1.Dir_logical > 0);
          if( stepDir != Axis1.getDRV_Dir() ){ // We have to change directions
            Axis1.setDRV_Dir(stepDir);
            dirChgWait = DRV_DIR_CHG_WAIT_US;
          }
          else dirChgWait = 0;

          segCount++;
          stepCount = 0;

          stepPhase++;
        }
        else {
          Axis1.Stop();
          ISR_STEP_THRESHOLD = ISR_STEP_1us * ISR_STEP_IDLE_US;
          ISR_STEP_RESET_TIMER;
        }
      }
      else {
        Axis1.Stop();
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
      ISR_STEP_THRESHOLD = ISR_STEP_1us * dirChgWait; // Change the interrupt timing to come back after the direction change wait is done (if needed)
      ISR_STEP_RESET_TIMER;
      waitFlag = true;
      return;
    }
    else { // If we have already waited OR if dirChgWait is zero, we can move on
      SET_M1_STEP_PIN_HIGH;
      waitFlag = false;
      stepPhase++;
    }
  }

  /****** Wait; keeping the pulse HIGH for DRV_MIN_PULSE_TIME_US, then Set step pin low ******/
  if (stepPhase == 2) {
    if(!waitFlag){
      ISR_STEP_THRESHOLD = ISR_STEP_1us * DRV_MIN_PULSE_TIME_US; // Change the interrupt timing to come back after the pulse wait is done
      ISR_STEP_RESET_TIMER;
      waitFlag = true;
      return;
    }
    else {
      SET_M1_STEP_PIN_LOW;

      stepsRemainingInSegment--;
      Axis1.Position_steps += Axis1.Dir_logical;

      waitFlag = false;
      stepPhase++;
    }
  }

  /****** Kinematic calculations to determine the idle time for the current step, and wait. ******/
  if (stepPhase == 3){
    if(!waitFlag){
      // Preemptively setting the ISR return time based on our current velocity.
      // Later, we will change this to the result of the calculation.
      ISR_STEP_THRESHOLD = ISR_STEP_1us * Axis1._minStepPeriod_us; // We should make sure we have at least enough time for the velocity calc.
      currentVelocity_un_s = ( (abs(currentVelocity_un_s) < Axis1._minVelocity_un_s) ? Axis1._minVelocity_un_s : abs(currentVelocity_un_s) ) * Axis1.Dir_logical;
      ISR_STEP_THRESHOLD = ISR_STEP_1us * ((1000000.0f / abs(currentVelocity_un_s)) - DRV_MIN_PULSE_TIME_US);
      waitFlag = true;

      double targetMicros = 0;
      uint32_t microsUntilNextStep = 0;

      /* This is based off the whole s = v0*t + 1/2*a*t^2 thing; solving it with the quadratic formula to determine step time. */
      double discriminant = currentVelocity_un_s * currentVelocity_un_s + 2 * accel_un_s2 * (double)Axis1.Dir_logical;

      double oldVelocity_un_s = currentVelocity_un_s;

      /* If the discriminant is negative, that means we have slowed down too quickly,
        and should finish the segment at minimum speed. */
      if (discriminant < 0){
        microsUntilNextStep = Axis1._maxStepPeriod_us;
        currentVelocity_un_s = (double)Axis1.Dir_logical * Axis1._minVelocity_un_s;
        errorAccumulator_us = 0;
      }
      else {        
        if(accel_un_s2 != 0){          
          /* WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING */
          // WARNING: The square root function here can take longer than the amount of time that we actually have to play here, which can screw everything up at high speeds.
          currentVelocity_un_s = sqrt(discriminant); // We actually need to use the theoretical velocity that we *would* get to if this was a continuous operation, which ends up being the root of the discriminant. Confirm with vf^2 = v0^2 + 2*a*s
          /* The ± sign to solve the quadratic follows the current step direction. Not that this really looks like the quadratic formula anymore... but it was once... */
          targetMicros = 1000000.0f * ( currentVelocity_un_s * (double)Axis1.Dir_logical - oldVelocity_un_s) / accel_un_s2;       
          /* WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING WARNING */
        }
        else {
          targetMicros = 1000000.0f / abs(currentSeg->initialVelocity_un_s);
          currentVelocity_un_s = currentSeg->initialVelocity_un_s;
        }

        if(targetMicros > (double)Axis1._maxStepPeriod_us) {
          targetMicros = (double)Axis1._maxStepPeriod_us;
          currentVelocity_un_s = (double)Axis1.Dir_logical * Axis1._minVelocity_un_s;
        }
        if(targetMicros < (double)Axis1._minStepPeriod_us) {
          targetMicros = (double)Axis1._minStepPeriod_us;
          currentVelocity_un_s = (double)Axis1.Dir_logical * Axis1._maxVelocity_un_s;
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
      // if(segCount < NUM_SEGS_RECORDED) {
      //   bool record = stepCount < (STEPS_PER_ENTRY / 2); // Record the first few steps in the segment
      //   record = record | ( stepsRemainingInSegment < (STEPS_PER_ENTRY / 2) ); // Record the last few steps in the segment
      //   record = record & (stepCount < STEPS_PER_ENTRY);

      //   if(record){
      //     StepJournal[segCount][stepCount].direction = Axis1.Dir_logical;
      //     StepJournal[segCount][stepCount].acc = accel_un_s2;
      //     StepJournal[segCount][stepCount].vel = currentVelocity_un_s;
      //     StepJournal[segCount][stepCount].err = errorAccumulator_us;
      //     StepJournal[segCount][stepCount].det = discriminant;
      //     StepJournal[segCount][stepCount].stepTime = targetMicros;

      //     stepCount++;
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

void ISR_TICK(){
  static uint32_t Count;

  TC1->TC_CHANNEL[0].TC_SR; // Read and clear the status register
  if(Count == 2000){
    SET_M1_DIR_PIN_LOW;
    SET_LED_PIN_LOW;
  }
  else if(Count == 4000){
    Count = 0;

    SET_M1_DIR_PIN_HIGH; // direction pin HIGH
    SET_LED_PIN_HIGH;
  }

  Count++;
}