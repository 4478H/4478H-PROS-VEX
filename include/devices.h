#pragma once

// Every motor, sensor, and piston on the robot, plus the LemLib chassis setup
// Ports and settings live in devices.cpp

#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"

using namespace pros;
using namespace lemlib;

extern Controller controller;

// ---------------- Motors ----------------
// Drivetrain
extern MotorGroup left_motors;
extern MotorGroup right_motors;
extern MotorGroup all_motors;
extern Motor mBackLeft;
extern Motor mMidLeft;
extern Motor mBackRight;
extern Motor mMidRight;
// Lift
extern Motor liftLeft;
extern Motor liftRight;
extern Motor liftHalfLeft;  // half motor, port 19
extern Motor liftHalfRight; // half motor, port 21 (reversed)
extern MotorGroup Lift;
// Intake
extern Motor bottomStage;
extern Motor topStage;
extern MotorGroup intake;
// Toggle
extern MotorGroup toggleMotors; // 2 half motor toggles, run together

// ---------------- Sensors ----------------
extern Imu imu;
extern Distance backDistance;
extern Distance clawDistance;
extern Distance rightDistance;
extern Optical colorSens;
// extern adi::DigitalIn autonLimitSwitch; // press to cycle through auton routes

// ---------------- Pneumatics ----------------
extern adi::Port clamp; // HIGH = open, LOW = closed
extern adi::Port wing;
extern adi::Port toggleHolder;

// ---------------- LemLib ----------------
extern lemlib::TrackingWheel left_tracking_wheel;
extern lemlib::TrackingWheel right_tracking_wheel;
extern pros::Rotation horizontal_rotation;
extern lemlib::TrackingWheel horizontal_tracking_wheel;
extern lemlib::Drivetrain drivetrain;
extern OdomSensors sensors;
extern ControllerSettings lateral_controller;
extern ControllerSettings angular_controller;
extern ExpoDriveCurve throttle_curve;
extern lemlib::Chassis chassis;
