/* commands.h
 *
 * Serial console commands for the SingleAxisSlider project
 */

#ifndef COMMANDS_H
#define COMMANDS_H

#include <Arduino.h>
#include <SerialConsole.h>

// Forward declarations for functions defined in main.cpp
void Setup_Timer_StepperScheduler();

// Helper function to parse optional velocity and acceleration parameters
// Returns true if successful, false if there was an error
bool parseVelAccelParams(double& velocity_mm_s, double& accel_mm_s2) {
  // Parse optional velocity parameter (default to max velocity)
  velocity_mm_s = Axis1.getMaxVelocity_mm_s();
  if(console.ArgCount >= 3){
    velocity_mm_s = atof(console.Arguments[2]);
    if(velocity_mm_s <= 0) velocity_mm_s = 0 - velocity_mm_s;
    if(velocity_mm_s > Axis1.getMaxVelocity_mm_s()){
      Serial.print("Warning: velocity clamped to max (");
      Serial.print(Axis1.getMaxVelocity_mm_s());
      Serial.println(" mm/s)");
      velocity_mm_s = Axis1.getMaxVelocity_mm_s();
    }
  }

  // Parse optional acceleration parameter (default to max acceleration)
  accel_mm_s2 = Axis1.getMaxAcceleration_mm_s2();
  if(console.ArgCount >= 4){
    accel_mm_s2 = atof(console.Arguments[3]);
    if(accel_mm_s2 <= 0) accel_mm_s2 = 0 - accel_mm_s2;
    if(accel_mm_s2 > Axis1.getMaxAcceleration_mm_s2()){
      Serial.print("Warning: acceleration clamped to max (");
      Serial.print(Axis1.getMaxAcceleration_mm_s2());
      Serial.println(" mm/s^2)");
      accel_mm_s2 = Axis1.getMaxAcceleration_mm_s2();
    }
  }

  return true;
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
  double position_mm = (double)Axis1.Position_steps / Axis1.getStepsPerDisp_un_mm();
  Serial.print("Position: ");
  Serial.print(position_mm);
  Serial.print(" mm (");
  Serial.print(Axis1.Position_steps);
  Serial.println(" steps)");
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
  Serial.print(distance_mm * Axis1.getStepsPerDisp_un_mm());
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
  double current_position_mm = (double)Axis1.Position_steps / Axis1.getStepsPerDisp_un_mm();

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
    Serial.print(distance_mm * Axis1.getStepsPerDisp_un_mm());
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

void cmd_SetMicrostepping(){
  if(console.ArgCount < 2){
    Serial.println("Error: requires 1 argument (microstepping denominator)");
    Serial.println("Usage: setMicrostep <denominator>");
    Serial.println("Valid values: 1, 2, 4, 8, 16, 32");
    Serial.print("Current microstepping: 1/");
    Serial.println(Axis1.getMicroStepMultiplier());
    return;
  }

  uint8_t denominator = (uint8_t)atol(console.Arguments[1]);

  // Validate input
  if(denominator != 1 && denominator != 2 && denominator != 4 &&
     denominator != 8 && denominator != 16 && denominator != 32){
    Serial.println("Error: Invalid microstepping value");
    Serial.println("Valid values: 1, 2, 4, 8, 16, 32");
    return;
  }

  Axis1.setMicrosteppingMode(denominator);

  Serial.print("Microstepping set to 1/");
  Serial.println(denominator);
  Serial.print("Steps per mm: ");
  Serial.println(Axis1.getStepsPerDisp_un_mm());
}

void cmd_SetMaxVelocity(){
  if(console.ArgCount < 2){
    Serial.println("Error: requires 1 argument (max velocity in mm/s)");
    Serial.println("Usage: setMaxVel <velocity_mm_s>");
    Serial.print("Current max velocity: ");
    Serial.print(Axis1.getMaxVelocity_mm_s());
    Serial.println(" mm/s");
    return;
  }

  double velocity_mm_s = atof(console.Arguments[1]);

  if(velocity_mm_s <= 0){
    Serial.println("Error: Velocity must be positive");
    return;
  }

  Axis1.setMaxVelocity_mm_s(velocity_mm_s);

  Serial.print("Max velocity set to ");
  Serial.print(velocity_mm_s);
  Serial.println(" mm/s");
  Serial.print("Max velocity (units/s): ");
  Serial.println(Axis1.getMaxVelocity_un_s());
}

void cmd_SetMaxAcceleration(){
  if(console.ArgCount < 2){
    Serial.println("Error: requires 1 argument (max acceleration in mm/s^2)");
    Serial.println("Usage: setMaxAccel <accel_mm_s2>");
    Serial.print("Current max acceleration: ");
    Serial.print(Axis1.getMaxAcceleration_mm_s2());
    Serial.println(" mm/s^2");
    return;
  }

  double accel_mm_s2 = atof(console.Arguments[1]);

  if(accel_mm_s2 <= 0){
    Serial.println("Error: Acceleration must be positive");
    return;
  }

  Axis1.setMaxAcceleration_mm_s2(accel_mm_s2);

  Serial.print("Max acceleration set to ");
  Serial.print(accel_mm_s2);
  Serial.println(" mm/s^2");
}

void cmd_PrintBuff(){
  Axis1.printBuff();
}

// Register all commands with the console
void RegisterCommands(){
  console.AddCommand("setHome", cmd_SetHome, "Set the step count to zero at the current location.");
  console.AddCommand("pos", cmd_Pos, "Print current position in mm and steps");
  console.AddCommand("mr", cmd_MoveRel, "Move relative distance in mm. Usage: moveRel <distance_mm> [velocity_mm_s] [accel_mm_s2]");
  console.AddCommand("ma", cmd_MoveAbs, "Move to absolute position in mm. Usage: moveAbs <position_mm> [velocity_mm_s] [accel_mm_s2]");
  console.AddCommand("stop", cmd_Stop, "Emergency stop - cancel all motion and clear buffers");
  console.AddCommand("debug", cmd_Debug, "Print motion buffer state");

  console.AddCommand("seg", cmd_Seg, "Schedule a motion segement directly.\nUseage: seg <steps> <init un/s> <final un/s> <acc un/s^2> <dir>");
  console.AddCommand("go", Setup_Timer_StepperScheduler);
  console.AddCommand("pb", cmd_PrintBuff, "Print buffer");
  console.AddCommand("sj", []() { Axis1.printStepJournal(); }, "Print step journal");
  console.AddCommand("cj", []() { Axis1.clearStepJournal(); }, "Clear step journal");

  console.AddCommand("setMicrostep", cmd_SetMicrostepping, "Set microstepping denominator (1, 2, 4, 8, 16, 32). Usage: setMicrostep <denominator>");
  console.AddCommand("setMaxVel", cmd_SetMaxVelocity, "Set maximum velocity in mm/s. Usage: setMaxVel <velocity_mm_s>");
  console.AddCommand("setMaxAccel", cmd_SetMaxAcceleration, "Set maximum acceleration in mm/s^2. Usage: setMaxAccel <accel_mm_s2>");
}

#endif // COMMANDS_H
