#include "devices.h"

// Negative port numbers mean the motor is reversed

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// ---------------- Motors ----------------
// Drivetrain, 2 motors per side, blue (600 rpm) cartridges
pros::MotorGroup right_motors({10, -9}, pros::MotorGearset::blue);
pros::MotorGroup left_motors({-19, 18}, pros::MotorGearset::blue);
pros::MotorGroup all_motors({-9, -19, 18, 10}, pros::MotorGearset::blue);
// Single drive motors, drivePID reads each one to take the median
pros::Motor mBackLeft(-19, pros::MotorGearset::blue);
pros::Motor mMidLeft(18, pros::MotorGearset::blue);
pros::Motor mBackRight(10, pros::MotorGearset::blue);
pros::Motor mMidRight(-9, pros::MotorGearset::blue);

// Lift, cascade with 2 full motors + 2 half (5.5W) motors, all 200 rpm
pros::Motor liftLeft{-17, pros::MotorGearset::green};
pros::Motor liftRight{7, pros::MotorGearset::green};
pros::Motor liftHalfLeft{16, pros::MotorGearset::green};
pros::Motor liftHalfRight{-6, pros::MotorGearset::green};
pros::MotorGroup Lift({7, -17, 16, -6}, pros::MotorGearset::green);

// Intake
pros::Motor bottomStage{11, pros::MotorGearset::blue};
pros::Motor topStage{2, pros::MotorGearset::green};
pros::MotorGroup intake({11, 2});
// 2 motorized toggles on 5.5W half motors, held L1 spins both together
// TODO: put in the real ports, make one negative if it spins the wrong way
pros::MotorGroup toggleMotors({5, -4}, pros::MotorGearset::green);

// ---------------- Sensors ----------------
pros::Imu imu(8);
// WARNING: port 8 is also the left middle drive motor, move this before using color sort
// Optical sensor is NOT on the robot right now. Port 21 is the right half lift motor.
// Kept only so colorSort.cpp still compiles; nothing calls it. Give it a free port if it goes back on.
pros::Optical colorSens(21);
// Back distance sensor is NOT on the robot right now. Port 1 is the RIGHT distance sensor.
// Kept only so opticalAlign.cpp still compiles; nothing calls alignToLongGoal().
// If you call it, it will read the right sensor. Give it a free port if the back sensor goes back on.
pros::Distance backDistance(21);
pros::Distance clawDistance(11);  // front claw sensor
pros::Distance rightDistance(1);   // right side, used by wallReset.cpp
// adi::DigitalIn autonLimitSwitch('G'); // not on the robot right now  

// ---------------- Pneumatics ----------------
adi::Port clamp('B', E_ADI_DIGITAL_OUT);
adi::Port wing('H', E_ADI_DIGITAL_OUT);
adi::Port toggleHolder('C', E_ADI_DIGITAL_OUT);

// ---------------- LemLib setup ----------------
Drivetrain drivetrain(&left_motors,  // left motor group
                      &right_motors, // right motor group
                      13,            // track width, in inches
                      2.75,          // wheel diameter, in inches
                      450,           // drivetrain rpm, 600 rpm * 36/48
                      2            // horizontal drift
);

// The drive motors double as vertical tracking wheels
lemlib::TrackingWheel left_tracking_wheel(&left_motors, drivetrain.wheelDiameter, -drivetrain.trackWidth / 2.0f, drivetrain.rpm);
lemlib::TrackingWheel right_tracking_wheel(&right_motors, drivetrain.wheelDiameter, drivetrain.trackWidth / 2.0f, drivetrain.rpm);

// Horizontal tracking wheel on a rotation sensor, 4" behind the center
pros::Rotation horizontal_rotation(13);
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_rotation, lemlib::Omniwheel::NEW_2, -4);

OdomSensors sensors(&left_tracking_wheel,       // vertical tracking wheel 1 (left drive)
                    &right_tracking_wheel,      // vertical tracking wheel 2 (right drive)
                    nullptr,                    // horizontal tracking wheel 1
                    nullptr,                    // horizontal tracking wheel 2
                    &imu                        // inertial sensor
);

// Lateral (driving straight) PID controller
ControllerSettings lateral_controller(12.2,  // proportional gain (kP)
                                      0,   // integral gain (kI)
                                      2.8,   // derivative gain (kD)
                                      3,   // anti windup
                                      1, // small error range, in inches
                                      100, // small error range timeout, in milliseconds
                                      3, // large error range, in inches
                                      500, // large error range timeout, in milliseconds
                                      8   // maximum acceleration (slew)
);

// Angular (turning) PID controller
ControllerSettings angular_controller(3.5,  // proportional gain (kP)
                                      0,    // integral gain (kI)
                                      19, // derivative gain (kD)
                                      0,    // anti windup
                                      1,  // small error range, in degrees
                                      100,  // small error range timeout, in milliseconds
                                      3,  // large error range, in degrees
                                      300,  // large error range timeout, in milliseconds
                                      0     // maximum acceleration (slew)
);

// Input curve for throttle during driver control
ExpoDriveCurve throttle_curve(3,    // joystick deadband out of 127
                              0,    // minimum output where drivetrain will move out of 127
                              1.019 // expo curve gain
);

lemlib::Chassis chassis(drivetrain,         // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors,            // odometry sensors
                        &throttle_curve);
