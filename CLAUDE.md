# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Arduino Due firmware for the SingleAxisSlider CNC control system. Controls a stepper motor via DRV8825 driver with hardware timer-based interrupt scheduling for precise step generation.

**Hardware**: Arduino Due (84 MHz ARM Cortex-M3)
**Current Version**: v0 (2025-11-15)

## Pin Configuration

- `PIN_DRIVER_WAKE` (23): DRV8825 wake signal
- `PIN_MOTOR1_NEN` (45): Motor enable (active LOW)
- `PIN_MOTOR1_STEP` (47): Step signal (PIOC bit 16)
- `PIN_MOTOR1_DIR` (46): Direction signal (PIOC bit 17)

Direction convention: `1` = towards flange bearing, `0` = towards motor

## Build and Upload

Standard Arduino IDE workflow:
```bash
# Verify/compile
arduino-cli compile --fqbn arduino:sam:arduino_due_x SingleAxisSlider.ino

# Upload to Arduino Due (programming port)
arduino-cli upload -p <PORT> --fqbn arduino:sam:arduino_due_x SingleAxisSlider.ino
```

Replace `<PORT>` with COM port (Windows) or /dev/ttyACM0 (Linux/Mac).

## Architecture

### Timer System

The firmware uses three hardware timers with different priorities:

**TC8 (Timer Counter 2, Channel 2)** - Stepper Scheduler
- Frequency: 1 MHz (42 MHz / 42)
- ISR: `TC8_Handler()`
- Purpose: Generates step pulses via direct PIO register manipulation
- Timing: Step HIGH at count=1, LOW at count=5, resets at count=1000

**TC3 (Timer Counter 1, Channel 0)** - Kernel Scheduler
- Frequency: 1 kHz (2.625 MHz / 2625)
- ISR: `TC3_Handler()`
- Purpose: Direction changes and general scheduling
- Timing: Direction LOW at count=2000, HIGH at count=4000
- Priority: 5 (lower than stepper, higher than main loop)

**TC4 (Timer Counter 1, Channel 1)** - Fast Microsecond Counter
- Frequency: 42 MHz (free-running)
- Function: `micros_fast()` - high-resolution timing without interrupt overhead

### SerialConsole Library

Custom command-line interface system with dynamic command registration:

**Initialization** (Modern API):
```cpp
SerialConsole console(
  ([]() {
    SerialConsoleConfig cfg = PuttyMode();
    cfg.scanPeriod_ms = 100;
    return cfg;
  })()
);
```

**Command Registration** (Modern API):
```cpp
console.AddCommand("commandname", my_function, "Help text for command");
```

**Command Function Implementation**:
```cpp
void my_function() {
  // Check argument count (ArgCount includes the command name)
  if(console.ArgCount < 3) {
    Serial.println("Error: requires 2 arguments");
    return;
  }

  // Access arguments via console.Arguments[1], console.Arguments[2], etc.
  // NOTE: Arguments[0] is the command name itself
  // NOTE: Use Arguments[] directly, NOT GetArg()
  uint32_t param1 = (uint32_t)atol(console.Arguments[1]);
  int32_t param2 = (int32_t)atol(console.Arguments[2]);
}
```

Built-in `help` command lists available commands or shows help for specific command.

## Critical Implementation Details

- **Direct PIO Register Access**: Step generation uses `PIOC->PIO_ODSR` direct manipulation for microsecond-level timing precision, bypassing `digitalWrite()` overhead
- **Interrupt Safety**: Timer ISRs must be fast and non-blocking; shared variables between ISRs and main code need `volatile` qualifier
- **ARM-Specific Code**: Timer setup uses SAM3X8E-specific registers (PMC, TC, NVIC) - not portable to AVR Arduinos
- **Thread Functions**: `THREAD_t1()` and `THREAD_t2()` exist but are currently unused (loop() is empty); control logic runs in timer ISRs

## Development Notes

- Current implementation has stepper/direction control in ISRs but no higher-level motion planning
- SerialConsole is included but not instantiated in setup - serial interaction framework is ready but unused
- The term "thread" in function names refers to periodic tasks, not OS threads (bare metal firmware)
