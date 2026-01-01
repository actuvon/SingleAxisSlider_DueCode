/*
  PendSV Interrupt Timing Test

  This test replicates the stepper timer (TC8) and PendSV interrupt configuration
  to verify that PendSV actually runs and measure its execution time.

  Test procedure:
  1. TC8 runs at 1 MHz (every 1 microsecond)
  2. TC8 triggers PendSV with same priority settings as main code
  3. PendSV has a 5us busywait
  4. TC8 counts how many microseconds until PendSV completes
  5. Main loop reports the count to serial once per second
*/

#include <Arduino.h>

#define SET_LED_PIN_HIGH PIOB->PIO_ODSR |=  PIO_ODSR_P27
#define SET_LED_PIN_LOW  PIOB->PIO_ODSR &= ~PIO_ODSR_P27

// Shared variables for TC8 test
volatile uint32_t testCycleCounter = 0;  // Count microseconds between tests
volatile uint32_t calcRunCount = 0;      // How many times calculation has run

// Forward declarations
void Setup_Timer_TC8();

void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println("=== TC8 Inline Calculation Test ===");
  Serial.println("TC8 runs at 1 MHz normally, slows to 20 kHz (50us) during calculation");
  Serial.println("Calculation has 5us busywait. Reporting count once per second...\n");

  pinMode(LED_BUILTIN, OUTPUT);

  Setup_Timer_TC8();

  Serial.print("TC8 priority: ");
  Serial.println(NVIC_GetPriority(TC8_IRQn));
  Serial.println();
}

void loop() {
  static uint32_t lastReport_ms = 0;
  static uint32_t loopCount = 0;

  loopCount++;

  if(millis() - lastReport_ms >= 1000) {
    lastReport_ms = millis();

    // Disable interrupts during serial output to prevent interference
    noInterrupts();

    Serial.print("Loop count: ");
    Serial.print(loopCount);
    Serial.print(" | Calc runs: ");
    Serial.println(calcRunCount);

    interrupts();

    loopCount = 0;
    calcRunCount = 0;
  }
}

// TC8 Handler - runs at variable frequency
void TC8_Handler() {
  TC2->TC_CHANNEL[2].TC_SR; // Read and clear status register

  // Increment test cycle counter
  testCycleCounter++;

  // Run calculation every 10000 microseconds (10ms)
  if(testCycleCounter >= 10000) {
    testCycleCounter = 0;

    // Slow down TC8 to 20 kHz (50us period) by setting RC = 2100
    TC2->TC_CHANNEL[2].TC_RC = 2100;

    // Turn on LED to show we're calculating
    SET_LED_PIN_HIGH;

    // 5 microsecond busywait (simulates kinematic calculation)
    // At 84 MHz, that's 84 cycles per microsecond = 420 cycles total
    for(volatile int i = 0; i < 420; i++) {
      __NOP();
    }

    // Count how many times we run the calculation
    calcRunCount++;

    // Turn off LED
    SET_LED_PIN_LOW;

    // Restore TC8 to 1 MHz (RC = 42)
    TC2->TC_CHANNEL[2].TC_RC = 42;

    // Check if counter value is already >= RC (meaning we ran past the target)
    uint32_t currentCount = TC2->TC_CHANNEL[2].TC_CV;
    if(currentCount >= 42) {
      // We overshot - reset counter to 0 to resume ASAP
      TC2->TC_CHANNEL[2].TC_CCR = TC_CCR_SWTRG;
    }
  }
}


void Setup_Timer_TC8() {
  // Enable peripheral clock for TC2
  pmc_set_writeprotect(false);
  pmc_enable_periph_clk(ID_TC8);

  // Configure TC2 Channel 2 (TC8)
  TC2->TC_CHANNEL[2].TC_CCR = TC_CCR_CLKDIS;  // Disable clock
  TC2->TC_CHANNEL[2].TC_IDR = 0xFFFFFFFF;     // Disable all interrupts
  TC2->TC_CHANNEL[2].TC_SR;                   // Clear status register

  // Configure timer mode
  // MCK/2 = 84MHz/2 = 42MHz
  // We want 1 MHz, so we need RC=42
  TC2->TC_CHANNEL[2].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK1  // MCK/2 = 42 MHz
                             | TC_CMR_WAVE                 // Waveform mode
                             | TC_CMR_WAVSEL_UP_RC;        // Count up, reset on RC

  TC2->TC_CHANNEL[2].TC_RC = 42;  // Reset at count 42 -> 1 MHz frequency
  TC2->TC_CHANNEL[2].TC_RA = 0;   // Not used
  TC2->TC_CHANNEL[2].TC_RB = 0;   // Not used

  // Enable RC Compare interrupt
  TC2->TC_CHANNEL[2].TC_IER = TC_IER_CPCS;

  // Set interrupt priority (higher priority than PendSV)
  NVIC_SetPriority(TC8_IRQn, 1);
  NVIC_EnableIRQ(TC8_IRQn);

  // Start the timer
  TC2->TC_CHANNEL[2].TC_CCR = TC_CCR_CLKEN | TC_CCR_SWTRG;
}
