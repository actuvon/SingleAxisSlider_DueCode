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
void M1_Setup();
void Setup_Timer_StepperScheduler();
void Setup_Timer_KernelScheduler();
void Setup_Timer_FastMicros();
void Setup_PendSV();
uint32_t micros_fast();
void M1_SetDir(bool dir);
void M1_ChangeDir();
void cmd_SetHome();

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
#define ISR_CALC PendSV_Handler

SerialConsole console(
    ([]() {
        SerialConsoleConfig cfg = PuttyMode();
        cfg.scanPeriod_ms = 100;
        return cfg;
    })()
);

struct MotionSegment {
    uint32_t steps = 0;              // Number of steps in the segment
    uint32_t targetPeriod_us = 0;    // Try to get to this velocity (step period in us) and stay there
    int32_t targetVelocity_un_s = 0; // Try to get to this velocity (microsteps per second) and stay there. Positive towards the flange.
    int32_t accel_un_s2 = 0;         // Acceleration rate to work towards (in units of microsteps per second squared). Positive towards the flange.
};

/* 
TODO:
  - Make the motion plan buffer more of a 'private queue' by hiding the internals, and providing 'push' and 'pop' accessors.
    If the queue is empty, we pop a nullptr to indicate that the motion plan is empty. If the queue is full, the push function returns false.
    If the queue is not full, the push function returns a pointer to the segment that was just pushed, which will now be the last planned segment.
*/
struct Axis {
  int Position_steps = 0; // Our position in step units - assuming that we NEVER change our microstepping settings during runtime
  volatile int8_t Dir_logical = 0; // Current motor direction (logical) : 1 goes towards the flange and -1 goes towards the motor

  bool Stopped = true; // Indicate whether we are moving or stopped
  bool ActiveHoldWhenStopped = false; // When set to true, the motor will actively hold its position when stopped.
  uint32_t StepPeriod_us = (uint32_t)-1; // Step period (us), effectively our current velocity (time between motor steps)

  MotionSegment MotionPlan[128]; // The ISR will automatically execute any motion plan placed here. ROLLING BUFFER.
  volatile uint8_t _currentSegmentIX = 0; // The current (physically running) index of the rolling MotionPlan buffer.
  volatile uint8_t _nextUnplannedSegmentIX = 0; // The next available index in the MotionPlan buffer that hasn't already been scheduled. When this matches the current segment, we know it's time to stop and wait.

  /* Kinematics */
  float _maxAcceleration_mm_s2 = 1;
  float _maxVelocity_mm_s = 25;
  float _maxVelocity_un_s = 20000;
  float _minVelocity_mm_s = 0.01;
  float _minVelocity_un_s = 8;
  float _dispPerRev_mm_rev = 8;
  float _fullStepsPerRevolution_n_rev = 200;
  uint8_t _microStepMultiplier_un_n = 32;
  uint32_t _maxStepPeriod_us = 125000;
  uint32_t _minStepPeriod_us = 50;

  /* DRV8825 Stepper Driver Controls (Pin state variables) */
  bool DRV_Dir = 1; // DIR 1 goes towards the flange bearing and DIR 0 goes towards the motor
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

  // Convenience method to set microstepping mode: 0=full, 1=1/2, 2=1/4, 3=1/8, 4=1/16, 5,6,7=1/32
  inline void setMicrosteppingMode(uint8_t mode){
    setDRV_M0(mode & 0b001);
    setDRV_M1(mode & 0b010);
    setDRV_M2(mode & 0b100);
  }

  inline void Stop(){ // Don't put sleep or disable stuff in here. The ISR needs to run fast.
    Stopped = true;
  }
  inline void Go(){ // Don't put sleep or disable stuff in here. The ISR needs to run fast.
    Stopped = false;
  }
} Axis1;

uint8_t L1_motor1_Dir = 1; // DIR 1 goes towards the flange bearing and DIR 0 goes towards the motor

int counter = 0;

// Shared variables between ISR_STEP and ISR_CALC
volatile float calc_accel_un_s2 = 0;
volatile float calc_currentVelocity_un_s = 0;
volatile int8_t calc_Dir_logical = 0;
volatile float calc_errorAccumulator_us = 0;
volatile uint32_t calc_result_microsUntilNextStep = 0;
volatile float calc_result_currentVelocity_un_s = 0;
volatile float calc_result_errorAccumulator_us = 0;
volatile bool calc_ready = false;

void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println("Serial online");

  Setup_PendSV();
  Setup_Timer_StepperScheduler();
  //Setup_Timer_KernelScheduler(); // we are using a non-deterministic millis() timer for now, which is built-in to the SerialConsole object

  pinMode(LED_BUILTIN, OUTPUT);

  M1_Setup();

  console.AddCommand("setHome", cmd_SetHome, "Set the step count to zero at the current location.");
}

void loop() {
  console.Listen(); // Builtin millis() timer set to 10Hz
}

void M1_Setup(){
  pinMode(PIN_M1_NSLEEP, OUTPUT);
  pinMode(PIN_M1_NEN, OUTPUT);
  pinMode(PIN_M1_NRESET, OUTPUT);
  pinMode(PIN_M1_M0, OUTPUT);
  pinMode(PIN_M1_M1, OUTPUT);
  pinMode(PIN_M1_M2, OUTPUT);
  pinMode(PIN_M1_STEP, OUTPUT);
  pinMode(PIN_M1_DIR, OUTPUT);

  digitalWrite(PIN_M1_NSLEEP, HIGH);
  digitalWrite(PIN_M1_NEN, LOW);
  digitalWrite(PIN_M1_NRESET, HIGH);
  digitalWrite(PIN_M1_M0, HIGH);
  digitalWrite(PIN_M1_M1, HIGH);
  digitalWrite(PIN_M1_M2, HIGH);

  digitalWrite(PIN_M1_DIR, L1_motor1_Dir);
  digitalWrite(PIN_M1_STEP, LOW);
}

void cmd_SetHome(){
  Axis1.Position_steps = 0;
}

void M1_SetDir(bool dir){
  if(dir != L1_motor1_Dir){
    L1_motor1_Dir = dir;
    digitalWrite(PIN_M1_DIR, dir);
  }
}

void M1_ChangeDir(){
  L1_motor1_Dir = !L1_motor1_Dir;
  digitalWrite(PIN_M1_DIR, !L1_motor1_Dir);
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

#define DRV_DIR_CHG_WAIT_US 5 // When changing directions or mode, we have to wait a minimum of 650ns before taking a step.
#define DRV_MIN_PULSE_TIME_US 5 // The DRV8825 needs step pulses that are at least 1.9us long.
void ISR_STEP() {
  static uint32_t stepsRemainingInSegment = 0;
  static uint32_t microsUntilNextStep = 0;
  static uint32_t microsSinceLastStep = 0;
  static uint8_t dirChgWait = 0; // This gets set to DRV_DIR_CHG_WAIT_US when needed
  static float errorAccumulator_us = 0;
  static float accel_un_s2 = 0; // Moved out of phase 2 scope
  static float currentVelocity_un_s = 0; // Moved out of phase 3 scope

  /* stepPhase
  0 - Skip if we are still have steps left in the current segment
      Reset dirChgWait;
      Load next segment, or sleep;
      reset microsSinceLastStep;
      Determine if the direction is changing. If so, set dirChgWait to its value.
  1 - Wait for the direction change timer, then Set step pin high
  2 - Wait until microsSinceLastStep is DRV_MIN_PULSE_TIME_US+dirChgWait, then Set step pin low
  3 - Kinematic calculations to determine microsUntilNextStep
  4 - Wait until microsSinceLastStep reaches microsUntilNextStep, then...
        decrement stepsRemaining
        IF stepsRemaining == 0 then go to stepPhase 0, else go to stepPhase 1
  */
  static uint8_t stepPhase = 0;

  static MotionSegment* currentSeg = nullptr;

  TC2->TC_CHANNEL[2].TC_SR; // Read and clear status register
  microsSinceLastStep++; // This ISR runs at 1 MHz (every 1 microsecond)

  if (stepPhase == 0) { // Load the next motion segment
    if(stepsRemainingInSegment == 0){ // This SHOULD always be true if we're here anyway
      uint8_t currentIdx = Axis1._currentSegmentIX;
      uint8_t nextUnplannedIdx = Axis1._nextUnplannedSegmentIX;
      dirChgWait = 0;

      if(currentIdx != nextUnplannedIdx){ // We have a segment to load.
        currentSeg = &Axis1.MotionPlan[currentIdx];

        if(currentSeg != nullptr && currentSeg->steps > 0){ // The segment is real, not fake
          Axis1.Go();
          microsSinceLastStep = 0;
          stepsRemainingInSegment = currentSeg->steps;

          // Bitwise rollover
          Axis1._currentSegmentIX = (currentIdx + 1) & 0x7F;

          // Set logical direction based on target velocity sign
          Axis1.Dir_logical = (currentSeg->targetVelocity_un_s > 0) ? 1 : -1;

          bool stepDir = (Axis1.Dir_logical > 0);
          if( stepDir != Axis1.getDRV_Dir() ){ // We have to change directions
            Axis1.setDRV_Dir(stepDir);
            dirChgWait = DRV_DIR_CHG_WAIT_US;
          }
          else dirChgWait = 0;

          // Load acceleration from segment
          accel_un_s2 = (float)currentSeg->accel_un_s2;

          stepPhase++;
        }
        else Axis1.Stop();
      }
      else Axis1.Stop();
    }
    else stepPhase++; // It shouldn't even be possible for us to get here
    return; // Early exit for phase 0
  }

  if (stepPhase == 1) { // Wait for the direction change timer, then Set step pin high
    if(microsSinceLastStep >= (uint32_t)dirChgWait){
      SET_M1_STEP_PIN_HIGH;
      stepPhase++;
    }
    return; // Early exit
  }

  if (stepPhase == 2) { // Wait until microsSinceLastStep is DRV_MIN_PULSE_TIME_US+dirChgWait, then Set step pin low
    if(microsSinceLastStep >= (uint32_t)(DRV_MIN_PULSE_TIME_US + dirChgWait) ){
      SET_M1_STEP_PIN_LOW;
      dirChgWait = 0;
      stepPhase++;
    }
    return; // Early exit
  }

  if (stepPhase == 3){ // Kinematic calculations to determine microsUntilNextStep
    /* This is based off the whole s = v0*t + 1/2*a*t^2 thing; solving it with the quadratic formula to determine step time. */
    float determinate = currentVelocity_un_s * currentVelocity_un_s + 2 * accel_un_s2 * (float)Axis1.Dir_logical;

    /* If the determinate is negative, that means we have slowed down too quickly,
       and should finish the segment at minimum speed. */
    if (determinate < 0){
      microsUntilNextStep = Axis1._maxStepPeriod_us;
      currentVelocity_un_s = (float)Axis1.Dir_logical * Axis1._minVelocity_un_s;
      errorAccumulator_us = 0;
    }
    else {
      /* The ± sign to solve the quadratic follows the current step direction */
      float targetMicros = (sqrt(determinate) * (float)Axis1.Dir_logical - currentVelocity_un_s) / accel_un_s2;
      currentVelocity_un_s = (float)Axis1.Dir_logical * 1000000.0f / targetMicros;

      if(targetMicros > (float)Axis1._maxStepPeriod_us) {
        targetMicros = (float)Axis1._maxStepPeriod_us;
        currentVelocity_un_s = (float)Axis1.Dir_logical * Axis1._minVelocity_un_s;
      }
      if(targetMicros < (float)Axis1._minStepPeriod_us) {
        targetMicros = (float)Axis1._minStepPeriod_us;
        currentVelocity_un_s = (float)Axis1.Dir_logical * Axis1._maxVelocity_un_s;
      }

       microsUntilNextStep = (uint32_t)targetMicros;

       /* We can only wait for a finite number of microseconds. At high speeds, the rounding errors
          can result in zero acceleration/deceleration, so we need to keep track of those rounding errors,
          accumulating them and then reclaiming them when they get big enough. */
       errorAccumulator_us += targetMicros - (float)microsUntilNextStep;

       if(errorAccumulator_us >= 0.5f) {
        microsUntilNextStep += 1;
        errorAccumulator_us -= 1.0f;
       }
       else if(errorAccumulator_us < -0.5f){
        microsUntilNextStep -= 1;
        errorAccumulator_us += 1.0f;
       }
    }

    stepPhase++;
    return; // Early exit
  }

  if (stepPhase == 4){
    if(microsSinceLastStep > microsUntilNextStep){
      stepsRemainingInSegment--;

      // Update position using logical direction
      Axis1.Position_steps += Axis1.Dir_logical;

      if(stepsRemainingInSegment == 0) {
        stepPhase = 0;
        microsSinceLastStep = 0;
      }
      else {
        stepPhase = 1;
        microsSinceLastStep = 0;
      }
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