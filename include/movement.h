#ifndef __MOVEMENT__
#define __MOVEMENT__

#include "main.h"
#include "lemlib/chassis/chassis.hpp"

using namespace pros;

// ---------------- Intake ----------------
extern void Intake(double direction = 1); // 1 for intake, -1 for outtake
extern void scoreMid();
extern void load();
extern void stopIntake();
extern void outake(int time);             // runs the intake out for time ms
extern void outakeSkills(int time);       // slower outtake for skills
extern void scoreMidSkills();

// ---------------- Driving ----------------
// Slew rate limiter used at the start of drivePID
extern double slewStep;
extern double slew(double val, double fwdVal);

// Gains for drivePID
extern double drive_kP;
extern double drive_kI;
extern double drive_kD;
// Heading hold gain for drivePID, uses the IMU to stop drift. 0 turns it off
extern double drive_heading_kP;

// Drive straight using the drive motor encoders
// fwdVal: distance in inches, negative drives backwards
// maxSpeedPercent: speed cap, 0-100 (100 = full power, 127)
// timeout: give up after this many ms
extern void drivePID(double fwdVal, double maxSpeedPercent = 100.0, double timeout = 3000);

// Same as drivePID, but you choose whether the code after it waits
// waitUntilDone: true = wait for the drive to finish (same as drivePID)
//                false = start the drive and move on to the next line right away
extern void drivePIDAsync(double fwdVal, double maxSpeedPercent = 100.0, double timeout = 3000, bool waitUntilDone = false);

// Pauses until a drivePIDAsync move running in the background has finished
extern void waitForDrive();

// LemLib turnToHeading that adds a minimum speed on small turns so they don't stall
extern void turnToHeadingSmart(float theta, int timeout, lemlib::TurnToHeadingParams params = {}, bool async = true);

// ---------------- Override helpers ----------------
extern void grabPin();
extern void releasePin();
// backupDist: inches to back up into the Toggle
extern void setToggle(double backupDist = 6);
// preset: lift height from liftControl.cpp, approachDist: inches to drive in over the Goal
extern void placePin(int preset, double approachDist = 6);
// Fires the toggle holder piston (port A), call again to pull it back
extern void triggerToggleHolder();
// Spins the motorized toggles for TOGGLE_TIME ms (set in movement.cpp), then stops
extern void toggle();

// ---------------- Toggle color sensor ----------------
enum class ToggleColor { RED, BLUE, UNKNOWN };
// Call once in initialize(), sets the optical sensor to fast readings with the LED on
extern void initToggleSensor();
// What color the optical sensor sees on the toggle right now
extern ToggleColor getToggleColor();
// Spins the toggle motors until the sensor sees wantRed's color, then brakes right away.
// Does nothing if it's already that color. Returns true if it got there before timeout (ms).
// If the sensor is unplugged it does the old timed toggle() instead and returns false
extern bool toggleToColor(bool wantRed, int timeout = 1000);
// Same thing using our alliance color from the auton selector
extern bool toggleToAlliance(int timeout = 1000);
// Shows the color, hue, and saturation on a brain screen line, use it to tune the hue ranges
extern void printToggleColor(int line = 2);
// Use right after an async move, stops it when the claw sensor sees a Pin
extern void stopAtPin(int pinDist);
// Closes the clamp and lifts it a little, use after grabbing a Pin in auton
extern void grab();
// Grabs in the background when the claw sensor sees a Pin and stops the current move, the route keeps running
extern void grabPin(int pinDist, int timeout);
// Pauses until a background grabPin has grabbed or given up
extern void waitForGrab();
// Resets x and y off the Goal or loader the claw is on, keeps heading (works at any angle)
extern void resetOnGoal(float x, float y);

#endif
