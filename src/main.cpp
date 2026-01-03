/* SingleAxisSlider.ino

  This program is intended to run the main microcontroller for the SingleAxisSlider project.
  The main microcontroller is an Arduino Due.
  The Arduino Due controlls a stepper motor using a DRV8825 stepper driver.

  Current version:  v0
  Version date:     2025-11-15

  2025-11-15 [v0]
    Putting in the program description and getting some basics set up to test
    the motor....
  2026-01-02 [v0.1]
    We have working trapezoidal motion profiles and a SerialConsole that lets us move
    to arbitrary absolute or relative positions at any speed and acceleration we want.
*/

#include <Arduino.h>
#include <SerialConsole.h>
#include "Axis.h"

// Forward declarations
void Setup_Timer_StepperScheduler();
void Setup_Timer_KernelScheduler();
void Setup_Timer_FastMicros();
uint32_t micros_fast();
void M1_SetDir(bool dir);
void M1_ChangeDir();

extern const int PIN_M1_NSLEEP = 49; // C14
extern const int PIN_M1_NEN = 46;    // C17
extern const int PIN_M1_NRESET = 51; // C12
extern const int PIN_M1_NFAULT = 47; // C16

// Microstepping options. Mode2 is the MSB. Zero is full stepping. 5, 6, or 7 is 1/32 microstepping.
extern const int PIN_M1_M0 = 52; // B21
extern const int PIN_M1_M1 = 50; // C13
extern const int PIN_M1_M2 = 53; // B14

// TODO: Make a template FastPin class. That way you can make compile-time methods of the Axis class that run exactly as fast as macros, but with better organization
extern const int PIN_M1_STEP = 44; // C19
extern const int PIN_M1_DIR = 48;  // C15

#define SET_LED_PIN_HIGH PIOB->PIO_ODSR |=  PIO_ODSR_P27
#define SET_LED_PIN_LOW  PIOB->PIO_ODSR &= ~PIO_ODSR_P27

#define ISR_STEP TC8_Handler
#define ISR_TICK TC3_Handler

SerialConsole console(
    ([]() {
        SerialConsoleConfig cfg = PuttyMode();
        cfg.scanPeriod_ms = 100;
        cfg.numCommands = 20;
        cfg.maxNumArgs = 10;
        return cfg;
    })()
);

// Instantiate Axis1 with kinematic parameters: maxVel=50 mm/s, minVel=0.01 mm/s, maxAccel=150 mm/s^2 dispPerRev=8mm, fullStepsPerRev=200, microstepping=8
Axis Axis1(50.0f, 0.01f, 150.0f, 8.0f, 200.0f, 8);

#include "commands.h"

void setup() {
  Serial.begin(115200);
  delay(10);
  Serial.println("Serial online");

  Setup_Timer_StepperScheduler(); // you can comment this out and use the "go" command instead if you want to queue some commands then inspect the buffer
  //Setup_Timer_KernelScheduler(); // we are using a non-deterministic millis() timer for now, which is built-in to the SerialConsole object

  pinMode(LED_BUILTIN, OUTPUT);

  Axis1.begin();

  RegisterCommands();
}

void loop() { console.Listen(); }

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

void ISR_STEP() {
  Axis1.StepperControllerISR();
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