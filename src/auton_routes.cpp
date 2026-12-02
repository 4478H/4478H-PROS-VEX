#include "lemlib/chassis/chassis.hpp"
#include "main.h"
#include "auton_routes.h"
#include "devices.h"
#include "movement.h"
#include "opticalAlign.h"
#include "liftControl.h"
#include "pros/device.hpp"
#include "pros/rtos.hpp"
#include <cmath>

// ---------------- Override starting positions ----------------
// Each Alliance owns two Quadrants and each Robot must start in a different one
//   Q1 = the Quadrant on your own Alliance Station wall
//   Q2 = the Quadrant on the side wall (the other Quadrant with your colored Goal)
// The Field is the same for red and blue when rotated 180 degrees, so red and
// blue run identical code. Q2 is a mirror image of Q1, so every route takes
// side = 1 for Q1 and side = -1 for Q2, which flips every turn
//
// Start: centered on your Quadrant's Toggle, roller facing it, about 1" gap,
// facing straight into the Field, preload in the clamp
//
// Field map in "Quadrant frame" (inches): origin is the Field center, +y points
// from our Toggle toward the center, +x points toward our other Quadrant
// (positions are from the official Field layout, Q2 is the same map with x flipped)
struct FieldPoint { double x; double y; };
static const FieldPoint START = {0, -55.5};          
static const FieldPoint ALLIANCE_GOAL = {24, -48};   // our colored Goal, empty at the start
static const FieldPoint NEUTRAL_GOAL = {-24, -48};   // already holds a yellow Pin, the Toggle makes it ours
static const FieldPoint YELLOW_PIN = {24, -24};      // yellow Pin in a Cup on the line between our two Quadrants,
                                                     // BOTH our robots can reach it, so only one may run a route that takes it
static const FieldPoint MID_PIN = {0, -24};          // red/blue Pin in a Cup on the Midfield corner straight ahead, one per Quadrant

static const double CLAMP_REACH = 10;     
static const double PLACE_APPROACH = 6;    
static const double WALL_CLEARANCE = 6;    // drive this far off the Toggle before turning so the robot does not swing into it
// TUNE: lift presets from liftControl.cpp
static const int ALLIANCE_GOAL_PRESET = 1;   // Pin straight onto the empty short Alliance Goal
static const int ALLIANCE_STACK_PRESET = 2;  // Pin + Cup on top of the Pin already in the Alliance Goal
static const int NEUTRAL_STACK_PRESET = 3;   // Pin + Cup on top of the yellow Pin on the taller Neutral Goal

static const double DEG_TO_RAD = 3.14159265 / 180.0;

// Where the robot is in the Quadrant frame, tracked from our own moves since
// drivePID tares the drive encoders, which throws off LemLib's x and y
static FieldPoint robotAt;

// Drive straight at the current heading and keep robotAt up to date
static void driveStraight(double dist, int side, double speed = 80, double timeout = 2000){
    double heading = chassis.getPose().theta * side * DEG_TO_RAD;
    drivePID(dist, speed, timeout);
    robotAt.x += dist * sin(heading);
    robotAt.y += dist * cos(heading);
}

// Turn to face a point, then drive at it and stop stopShort inches before it
// Returns the distance driven so a route can back out the same way
static double driveToward(FieldPoint target, double stopShort, int side, double speed = 80, double timeout = 2000){
    double dx = target.x - robotAt.x;
    double dy = target.y - robotAt.y;
    double heading = atan2(dx, dy) / DEG_TO_RAD;
    double dist = hypot(dx, dy) - stopShort;
    chassis.turnToHeading(heading * side, 900, {}, false);
    driveStraight(dist, side, speed, timeout);
    return dist;
}

// Drive up to a Pin standing in a Cup and clamp it, the Cup comes with it
static void pickUp(FieldPoint pin, int side){
    driveToward(pin, CLAMP_REACH, side, 60);
    grabPin();                        // TUNE: check the Cup stays nested under the Pin
}

// Drive up to a Goal and drop whatever is in the clamp on it
// Returns the distance driven so a route can back out the same way
static double scoreOn(FieldPoint goal, int preset, int side){
    double dist = driveToward(goal, CLAMP_REACH + PLACE_APPROACH, side);
    placePin(preset, PLACE_APPROACH);
    return dist;
}

static void startRoute(int side){
    chassis.setPose(0, 0, 0);
    robotAt = START;
    grabPin();                        // hold the preload so it does not fall out
    setToggle(6);                     // TUNE: gap between roller and Toggle
    driveStraight(WALL_CLEARANCE, side, 60, 1000);  // a Toggle only counts if no Robot is touching it
}

// Preload into our empty Alliance Goal, then back out the way we came
// so the next path clears the Goal we just scored on
static void preloadToAllianceGoal(int side){
    double toGoal = scoreOn(ALLIANCE_GOAL, ALLIANCE_GOAL_PRESET, side);   // about an 86 degree turn
    driveStraight(-toGoal, side, 60, 1000);
}


void threecup1goal(int i){
    chassis.setPose(0, 0, 0);
    drivePID(-2, 60, 500);
    liftToPreset(1, false, 1000, 127);
    chassis.moveToPose(-23.392, -53.723, 0, 3000, {.forwards = false, .lead = 0.6, .maxSpeed = 100});
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-2, 100, 1000);
    liftToPreset(0, false, 1000, 127);
    chassis.turnToHeading(180, 500);
    drivePID(2, 20, 500);
    clamp.set_value(HIGH);
    pros::delay(250);
    drivePID(-2, 50, 1000);
    chassis.turnToHeading(0, 500, {.maxSpeed = 30});
    liftToPreset(2, true, 1000, 70);
    drivePID(2, 30, 500);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-2, 90, 500);
    liftToPreset(0, false, 1000);
    chassis.moveToPose(-36.263, -53.387, 300, 3000, {.forwards = false, .lead = 0.6, .maxSpeed = 100});
    drivePID(6, 30, 1000);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPreset(3, false, 2000, 40);
    chassis.moveToPose(-29.995, -47.231, 90, 2000, {.lead = 0.2, .maxSpeed = 30});
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-5, 30, 500);
    liftToPreset(0, false, 1000, 127);
    chassis.turnToHeading(-90, 500);
    chassis.moveToPose(-33.353, -33.353, 45, 2000, {.lead = .02});
    drivePID(5, 20, 700);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPreset(3, false, 2000, 40);
    chassis.moveToPose(-23.28, -40.068, 180, 5000, {.forwards = true, .lead = 0.6, .maxSpeed = 40});
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-3, 10, 500);
    liftToPreset(0, false, 1000, 127);
}
void PIDTesting(int i){
chassis.setPose(0, 0, 0);
chassis.moveToPose(0, 24, 0, 2250);
chassis.turnToHeading(90, 500);
chassis.moveToPose(24, 24, 90, 2250);
}
void left3Pin(int i){
    chassis.setPose(0,0,0);
    liftToPreset(2, false, 500, 127);
    chassis.moveToPose(15.6, 57.3, 0, 2250, {.lead=0.02, .minSpeed=100}, false);
    pros::delay(300);
    liftToPreset(1, true, 200, 127);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-6, 100, 600);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(180, 550);
    chassis.moveToPose(7.4, 18, 170, 1750,{.lead=0.2, .minSpeed=120}, false);
    chassis.moveToPose(9.4, -11, 180, 1550,{.lead=0.002, .minSpeed=120}, false);
    clamp.set_value(HIGH);
    pros::delay(300);
    liftToPosition(30,400, 127);
    drivePID(-6, 80, 500);
    chassis.turnToHeading(0, 800);
    liftToPreset(3, false, 500, 127);
    chassis.moveToPose(16.3, 58.5, 0, 2350, {.lead=0.002, .minSpeed=90}, false);
    pros::delay(200);
    clamp.set_value(LOW);
    pros::delay(300);
    drivePID(-6, 100, 500);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(180, 600);
    chassis.moveToPose(9.7, -12.3, 180, 2300,{.lead=.002, .minSpeed=110}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPosition(25,350, 127);
    /*chassis.turnToHeading(0, 550);
    liftToPreset(4, true, 800, 127);
    chassis.moveToPose(17, 60.5, 0, 2500, {.lead=0.002, .minSpeed=85}, false);
    pros::delay(300);
    clamp.set_value(LOW);
    drivePID(-6, 100, 500);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(180, 550);
    chassis.moveToPose(6.5, 5, 180, 1800,{.lead=0.002, .minSpeed=120}, false);
    chassis.moveToPose(8, -10, 180, 1500,{.lead=0.002, .maxSpeed=90}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPosition(5,200, 127);
    */
    drivePID(-11.7, 100, 1200);
    liftToPreset(1, false, 500, 127);
    chassis.turnToHeading(90, 500);
    drivePID(28, 100, 2000);
    clamp.set_value(LOW);
}
void leftAlliance(int i){
    chassis.setPose(0,0,70);
    liftToPreset(1, false, 500, 127);
    chassis.moveToPose(24.8, 10.3, 70, 1200,{.maxSpeed = 127}, false);
    pros::delay(50);
    clamp.set_value(LOW);
    pros::delay(250);
    chassis.turnToHeading(90, 500);
    drivePIDAsync(-26, 90, 1000, false);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(180, 600);
    chassis.moveToPose(-7.2, -10, 180, 1200,{}, false);
    clamp.set_value(HIGH);
    pros::delay(300);

    liftToPosition(25, 200, 127);
    drivePID(-12, 180, 1000);
    chassis.turnToHeading(90, 600);
    liftToPreset(2, false, 500, 127);
    drivePID(28.5, 90, 1300);
    pros::delay(150);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-26, 90, 1500);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(180, 500);
    chassis.moveToPose(-7.2, -10, 180, 1300,{}, false);
    clamp.set_value(HIGH);
    pros::delay(300);

    drivePID(-12, 180, 1000);
    liftToPreset(3, false, 500, 127);
    drivePID(28.5, 90, 1300);
    pros::delay(150);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-26, 90, 1500);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(180, 600);
    chassis.moveToPose(-7.2, -10, 180, 1500,{}, false);
    clamp.set_value(HIGH);
    pros::delay(300);

    chassis.setPose(0,0,180);
    drivePID(-13.5, 180, 1000);
    liftToPreset(4, false, 500, 127);
    chassis.moveToPose(25, 15, 90, 1600,{.maxSpeed = 90}, false);
    pros::delay(150);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-26, 90, 1500);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(180, 600);
    chassis.moveToPose(-7.2, -10, 180, 1500,{}, false);
    clamp.set_value(HIGH);
    pros::delay(300);

    chassis.setPose(0,0,180);
    drivePID(-13.5, 180, 1000);
    liftToPreset(5, false, 500, 127);
    chassis.moveToPose(25, 15, 90, 1600,{.maxSpeed = 90}, false);
    pros::delay(150);
    clamp.set_value(LOW);
    pros::delay(250);
}
void left3PinMidRush(int i){
    chassis.setPose(0,0,0);
    liftToPreset(3, false, 500, 127);
    chassis.moveToPose(15.5, 54, 0, 2100, {.lead=0.002, .minSpeed=120}, false);
    liftToPreset(2, true, 250, 127);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-6, 100, 600);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(180, 550);
    chassis.moveToPose(6.5, 18, 160, 1700,{.lead=0.2, .minSpeed=120}, false);
    chassis.moveToPose(7, -10, 180, 1400,{.lead=0.002, .minSpeed=120}, false);
    clamp.set_value(HIGH);
    pros::delay(300);
    liftToPosition(8,200, 127);
    drivePID(-6, 100, 800);
    chassis.turnToHeading(50, 800);
    liftToPreset(4, false, 500, 127);
    chassis.moveToPose(68, 61, 55, 2000, {.lead=0.2, .minSpeed=110}, false);
    pros::delay(250);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-6, 100, 2000);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(-125, 500);
    chassis.moveToPose(6, -10, 180, 2500,{.lead=0.002, .minSpeed=120}, false);
    pros::delay(250);
    clamp.set_value(HIGH);
    pros::delay(400);
    drivePID(-6, 100, 800);
    chassis.turnToHeading(0, 500);
    liftToPreset(3, false, 500, 127);
    chassis.moveToPose(16, 55, 0, 2000, {.lead=0.2, .minSpeed=110}, false);
    pros::delay(250);
    clamp.set_value(LOW);

}
// Mirror of left3Pin, every x and heading is flipped
void right3Pin(int i){
    chassis.setPose(0,0,0);
    liftToPreset(2, false, 500, 127);
    chassis.moveToPose(-17, 56, 0, 2200, {.lead=0.002, .minSpeed=90}, false);
    pros::delay(300);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-6, 100, 600);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(180, 550);
    chassis.moveToPose(-5, 18, -160, 1700,{.lead=0.2, .minSpeed=90}, false);
    chassis.moveToPose(-5, -18, 180, 1400,{.lead=0.002, .minSpeed=90}, false);
    clamp.set_value(HIGH);
    pros::delay(300);
    liftToPosition(25,400, 127);
    drivePID(-6, 100, 500);
    chassis.turnToHeading(0, 550);
    liftToPreset(3, false, 800, 127);
    chassis.moveToPose(-21, 59, 0, 2300, {.lead=0.002, .minSpeed=90}, false);
    pros::delay(300);
    clamp.set_value(LOW);
    pros::delay(300);
    drivePID(-6, 100, 500);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(180, 800);
    chassis.moveToPose(-8, -18, 180, 2200,{.lead=.002, .minSpeed=90}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPosition(4,200, 127);
    drivePID(-6, 100, 500);
    chassis.turnToHeading(0, 550);
    liftToPreset(3, false, 500, 127);
    chassis.moveToPose(-24, 61 , 0, 2300, {.lead=0.002, .minSpeed=90}, false);
    pros::delay(300);
    clamp.set_value(LOW);
    drivePID(-6, 100, 500);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(180, 550);
    chassis.moveToPose(-8, 5, -160, 1800,{.lead=0.002, .minSpeed=120}, false);
    chassis.moveToPose(-8, -10, 180, 1400,{.lead=0.002, .maxSpeed=90}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPosition(5,200, 127);
    drivePID(-12, 100, 1000);
    liftToPreset(1, false, 500, 127);
    chassis.turnToHeading(-90, 450);
    drivePID(28, 100, 2000);
    clamp.set_value(LOW);
}
void skills(int i){
    chassis.setPose(0,0,0);
    liftToPreset(1, false, 1000, 127);
    chassis.moveToPose(20, 12, 90, 1300, {.lead=0.2, .minSpeed=90}, false);
    clamp.set_value(LOW);
    pros::delay(250);
    chassis.turnToHeading(90, 600);
    chassis.moveToPose(0, 24, 180, 1000, {false}, false);
    liftToPreset(0, false, 1000, 127);
    chassis.moveToPose(0, -6, 180, 1000, { .lead=0.2, .maxSpeed=110}, false);
    chassis.setPose(0,0,180);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPosition(25, 400, 127);
    chassis.moveToPose(0, 14, 90, 2000, {false}, false);
    liftToPreset(2, false, 1000, 127);
    chassis.moveToPose(24, 20, 90, 1500, {.lead=0.2, .minSpeed=90}, false);
    clamp.set_value(LOW);
    pros::delay(250);
    liftToPreset(0, false, 1000, 127);
    chassis.moveToPose(0, 0, 180, 1500, {false}, false);
    clamp.set_value(HIGH);
    pros::delay(250);

}





// ----------------- Vex Autons ---------------
void left6Pin(int i){
    chassis.setPose(62.568, -0.771, 270);
    toggle();
    liftToPreset(1, true, 500, 127);
    chassis.moveToPose(47.845, 20, 0, 1800, {.lead=0.3}, false);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(250);
    chassis.moveToPose(47.222, 9.182, 0, 1000, {false, }, true);
    chassis.turnToHeading(50, 700);
    chassis.moveToPose(61.647, 21.667, 75, 1500, {.lead=0.2, .minSpeed=90}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    chassis.turnToHeading(50, 800);
    chassis.moveToPose(54.688, -2.845, 75, 1300, {false}, false);
    chassis.turnToHeading(180, 800);
    liftToPreset(2, false, 500, 127);
    chassis.moveToPose(47.441, -16.736, 180, 1500, {.lead=0.2, .minSpeed=90}, false);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(250);
    chassis.moveToPose(47.441, -6.37, 180, 1000, {false}, false);
    chassis.turnToHeading(145, 800);
    chassis.moveToPose(61.75, -19.846, 125, 1500, {.lead=0.2, .minSpeed=90}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    chassis.moveToPose(47.234, -2.012, 125, 1500, {false}, false);
    chassis.turnToHeading(0, 800);
    liftToPreset(2, false, 500, 127);
    chassis.moveToPose(47.234, 16.233, 0, 1500, {.lead=0.2, .minSpeed=90}, false);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(250);
    chassis.moveToPose(47.234, 6.905, 0, 1500, {false}, false);
    chassis.turnToHeading(310, 800);
    chassis.moveToPose(35.773, 14.034, 310, 1500, {.lead=0.2, .minSpeed=90, .earlyExitRange = 4}, false);
    chassis.moveToPose(28.787, 18.691, 310, 1500, {.lead=0.2, .maxSpeed=70}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPreset(2, false, 500, 127);
    chassis.moveToPose(23.801, 39.254, 0, 1500, {.lead=0.2, .minSpeed=90}, false);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(250); 
    chassis.moveToPose(23.801, 28.886, 0, 1500, {false}, false);
    chassis.turnToHeading(65, 800);
    chassis.moveToPose(36.161, 37.601, 45, 1500, {.lead=0.2, .minSpeed=90, .earlyExitRange = 4}, false);
    chassis.moveToPose(41.842, 42.78, 45, 1500, {.lead=0.2, .maxSpeed=70}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPreset(3, false, 500, 127);
    chassis.moveToPose(47.027, 30.545, 180, 1500, {.lead=0.4, .minSpeed=90}, false);
    liftToPreset(2, false, 500, 127);
    clamp.set_value(LOW);
    drivePID(-6, 70, 500);
}
void left4Pin(int i){
    chassis.setPose(62.568, -0.771, 270);
    toggle();
    liftToPreset(1, true, 500, 127);
    drivePID(16.3, 80, 1000);
    chassis.turnToHeading(0, 800);
    drivePID(18, 80, 1500);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(HIGH);
    pros::delay(250);
    drivePID(-7, 80, 600);
    chassis.turnToHeading(-45, 800);
    drivePID(15, 80, 1000);
    drivePID(5, 30, 500);
    clamp.set_value(LOW);
    pros::delay(250);
    liftToPreset(2, false, 500, 127);
    chassis.turnToHeading(70, 800);
    drivePID(20, 80, 1500);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(HIGH);
    pros::delay(250);
    chassis.turnToHeading(90, 800);
    drivePID(-22, 80, 1000);
    chassis.turnToHeading(45, 800);
    drivePID(15, 40, 1000);
    clamp.set_value(LOW);
    pros::delay(250);
    liftToPreset(3, false, 500, 127);
    chassis.turnToHeading(195, 800);
    drivePID(18, 80, 1000);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(HIGH);
    pros::delay(250);

}
static const uint32_t NR_ML_UNTIL_MS      = 40000;  // don't start another NR matchload trip after this
static const uint32_t WALL_STACK_UNTIL_MS = 49000;  // don't start the wall stack after this
static const uint32_t PARK_UNTIL_MS       = 56000;  // only park if there's still time

static void setDown(int preset){
    liftToPreset(preset == 2 ? 0 : (preset > 0 ? preset - 1 : 0), false, 400, 127);
    clamp.set_value(LOW);
    pros::delay(200);
}

// From the R north place pose (46.9, 30.6, 180) into the top loader, grab, back out
static void loaderFromR(){
    chassis.moveToPose(46.9, 40.0, 180, 800, {.forwards=false}, false);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(40, 600);
    chassis.moveToPose(61.5, 59.2, 90, 1500, {.lead=0.3, .minSpeed=40}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    chassis.moveToPose(52.0, 58.5, 90, 800, {.forwards=false}, false);
}

// From the NR north place pose (47.441, -16.736, 180) up the west lane into the top loader
static void loaderFromNR(){
    chassis.moveToPose(47.441, -8.0, 180, 800, {.forwards=false}, false);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(320, 700);
    chassis.moveToPose(34.0, 2.0, 0, 1500, {.lead=0.3, .minSpeed=90, .earlyExitRange=4}, false);
    chassis.moveToPose(34.0, 34.0, 0, 1500, {.minSpeed=90, .earlyExitRange=4}, false);
    chassis.moveToPose(61.5, 59.2, 90, 1800, {.lead=0.3, .minSpeed=40}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    chassis.moveToPose(52.0, 58.5, 90, 800, {.forwards=false}, false);
}

// Backed out of the loader -> R north place pose
static void placeR(int preset){
    liftToPreset(preset, false, 500, 127);
    chassis.turnToHeading(200, 700);
    chassis.moveToPose(46.9, 30.6, 180, 1500, {.lead=0.3, .maxSpeed=100}, false);
    setDown(preset);
}

// Backed out of the loader -> down the west lane -> NR north place pose
static void placeNR(int preset){
    chassis.turnToHeading(216, 700);
    chassis.moveToPose(34.0, 34.0, 180, 1500, {.lead=0.2, .minSpeed=90, .earlyExitRange=4}, false);
    chassis.moveToPose(34.0, 0.0, 180, 1500, {.minSpeed=90, .earlyExitRange=4}, false);
    liftToPreset(preset, false, 500, 127);
    chassis.moveToPose(47.441, -16.736, 180, 1500, {.lead=0.4, .maxSpeed=80}, false);
    setDown(preset);
}

void vexSkills(int i){
    uint32_t t0 = pros::millis();
    auto elapsed = [&]() { return pros::millis() - t0; };

    // ---------- 1. toggle + preload -> R (level 1) ----------
    chassis.setPose(62.568, -0.771, 270);
    liftToPreset(1, false, 500, 127);
    toggle();                                                                          // right-wall toggle -> red
    chassis.moveToPose(47.845, 16.233, 0, 1000, {.lead=0.2, .minSpeed=90}, false);     // R from the south
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(200);

    // ---------- 2. corner pin (46.9, 47.5) -> R (level 2) ----------
    // Up the WEST side of R (x ~ 35), grab from the south-west, place on R from the north.
    chassis.moveToPose(47.845, 6.9, 0, 1000, {.forwards=false}, false);
    chassis.turnToHeading(310, 700);
    chassis.moveToPose(35.0, 16.0, 340, 1500, {.lead=0.2, .minSpeed=90, .earlyExitRange=4}, false);
    chassis.moveToPose(35.0, 32.0, 20, 1500, {.lead=0.2, .minSpeed=90, .earlyExitRange=4}, false);
    chassis.moveToPose(41.842, 42.78, 45, 1200, {.lead=0.2, .maxSpeed=70}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPreset(2, false, 500, 127);
    chassis.moveToPose(47.027, 30.545, 180, 1500, {.lead=0.4, .minSpeed=90}, false);
    setDown(2);

    // ---------- 3. TOP loader x3 -> R (levels 3, 4, 5), matchloads CUP ON THE BOTTOM ----------
    for (int preset = 3; preset <= 5; preset++) {
        loaderFromR();
        placeR(preset);
    }

    // ---------- 4. TOP loader -> EMPTY NR via the west lane, matchloads FACE DOWN ----------
    int nrLevel = 1;                       // 1st pin goes straight into the goal (preload height)
    bool atNR = false;
    while (nrLevel <= 3 && elapsed() < NR_ML_UNTIL_MS) {
        if (atNR) loaderFromNR(); else loaderFromR();
        placeNR(nrLevel);
        nrLevel++;
        atNR = true;
    }

    // ---------- 5. UPPER wall stack (68.5, 23.6) -> R (level 6), LAST grab ----------
    // R's top is a pin, so the wall stack's cup goes on it. Uses your tuned left6Pin poses.
    if (atNR && elapsed() < WALL_STACK_UNTIL_MS) {
        chassis.moveToPose(47.441, -4.501, 180, 1000, {.forwards=false}, false);
        liftToPreset(0, false, 500, 127);
        chassis.turnToHeading(30, 700);
        chassis.moveToPose(61.647, 21.667, 75, 1500, {.lead=0.2, .maxSpeed=80}, false);
        clamp.set_value(HIGH);
        pros::delay(250);
        chassis.moveToPose(50.0, 4.0, 40, 1200, {.forwards=false, .lead=0.2}, false);
        chassis.turnToHeading(0, 700);
        liftToPreset(6, false, 500, 127);
        chassis.moveToPose(47.234, 16.233, 0, 1500, {.lead=0.2, .maxSpeed=80}, false);  // R from the south
        setDown(6);                                                                      // R is now 6 high

        // ---------- 6. PARK IN MIDFIELD (+8), if there's time ----------
        // (12, 12) puts the robot inside the diamond, clear of the corner pins at
        // (23.5, 0) and (0, 23.5).
        if (elapsed() < PARK_UNTIL_MS) {
            chassis.moveToPose(47.234, 6.0, 0, 800, {.forwards=false}, false);
            liftToPreset(0, false, 500, 127);
            chassis.turnToHeading(275, 700);
            chassis.moveToPose(12.0, 12.0, 270, 1500, {.lead=0.2, .maxSpeed=100}, false);
        }
    }
}

void awpStack(int side){
startRoute(side);
preloadToAllianceGoal(side);
pickUp(YELLOW_PIN, side);                       // about 43 degrees, passes 16" from our Goal
scoreOn(ALLIANCE_GOAL, ALLIANCE_STACK_PRESET, side);
pickUp(MID_PIN, side);
scoreOn(NEUTRAL_GOAL, NEUTRAL_STACK_PRESET, side);   // passes 20" from the Pins on the Autonomous Line
}

void redLoaderSideOneGoal(int i){
    chassis.setPose(0,0,0);
    drivePID(4, 100, 600);
    drivePID(-7, 100, 600);
    drivePID(4, 100, 600);
    drivePID(-7, 100, 600);
    liftToPreset(3,false, 1000, 127);
   // drivePID(12, 127, 1500);
    //chassis.turnToHeading(90, 500);
    //drivePID(16.3, 100, 1500);
    chassis.moveToPose(17.8, 14.5, 90 ,1800, {.lead=0.2}, false);
    drivePID(3.8, 100, 600);
    liftToPreset(2, true, 400, 80);
    //pros::delay(250);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-6, 60, 600);
    liftToPreset(0, true, 500, 127);
    chassis.turnToHeading(138, 500);
    drivePID(13, 50, 1700);
    chassis.swingToHeading(180, DriveSide::RIGHT, 1300, {}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPreset(3, false, 1000, 80);
    chassis.turnToHeading(120, 900);
    drivePID(12, 100, 500);
    drivePID(-15, 50, 4000);
    chassis.turnToHeading(90, 700, {.maxSpeed = 90});
    drivePID(9.5, 50, 1500);
    liftToPreset(2, false, 1000, 80);
    //liftToPreset(1, false, 1000, 80);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-6, 100, 500);
    chassis.turnToHeading(-80, 500);
   // drivePID(24, 100, 1000);
   // chassis.turnToHeading(135, 500);
   // drivePID(90, 100, 1000);
    /*chassis.moveToPose(42.978, 6.38, 30 ,1500, {.lead=0.2,.maxSpeed = 100}, true);
    drivePID(3, 30, 500);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPreset(4, true, 1000, 40);
    chassis.moveToPose(30.884, 16.005, -90 ,1500, {.lead=0.3,.maxSpeed = 40}, true);
    clamp.set_value(LOW);
*/
}
void leftSideOneGoal(int i){
    chassis.setPose(0,0,0);
    drivePID(4, 100, 600);
    drivePID(-7, 100, 600);
    drivePID(4, 100, 600);
    drivePID(-7, 100, 600);
    liftToPreset(2,false, 1000, 127);
   // drivePID(12, 127, 1500);
    //chassis.turnToHeading(90, 500);
    //drivePID(16.3, 100, 1500);
    chassis.moveToPose(-18.1, 14.8, -90 ,1800, {.lead=0.2}, false);
    drivePID(3.8, 100, 600);
    liftToPreset(1, true, 400, 80);
    //pros::delay(250);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-6, 60, 600);
    liftToPreset(0, true, 500, 127);
    chassis.turnToHeading(-140, 500);
    drivePID(15, 50, 1700);
    chassis.swingToHeading(180, DriveSide::RIGHT, 1300, {}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPreset(3, false, 1000, 80);
    chassis.turnToHeading(-120, 900);
    drivePID(12, 100, 500);
    drivePID(-15, 50, 4000);
    chassis.turnToHeading(-90, 700, {.maxSpeed = 90});
    drivePID(9.5, 50, 1500);
    liftToPreset(2, false, 1000, 80);
    //liftToPreset(1, false, 1000, 80);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-6, 100, 500);
    chassis.turnToHeading(-30, 500);
    drivePID(24, 100, 1000);
    chassis.turnToHeading(-135, 500);
    drivePID(90, 100, 1000);
}
void loaderSide2Goal(int i){
    chassis.setPose(0,0,0);
    drivePID(-3, 60, 500);
    liftToPreset(1, false, 1000, 127);
    drivePID(16, 100, 1000);
    chassis.turnToHeading(90, 500);
    drivePID(15.5, 100, 1000);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-5, 60, 600);
    liftToPreset(0, false, 1000, 100);
    chassis.turnToHeading(150, 500);
    chassis.moveToPose(4.541, -23.386, 180 ,1500, {.lead=0.8,.maxSpeed = 100}, true);
    drivePID(2, 20, 500);
    clamp.set_value(HIGH);
    pros::delay(250);
    liftToPreset(2, true, 1000, 80);
    drivePID(-3, 20, 500);
    chassis.turnToHeading(0, 500, {.maxSpeed = 40});
    drivePID(5, 50, 800);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-5, 127, 500);
    liftToPreset(0, false, 1000, 100);
    chassis.moveToPose(-23.81, 1.138, 180 ,1500, {.forwards = false, .lead = 0.2, .maxSpeed = 100}, true);
    drivePID(4, 20, 500);
    clamp.set_value(HIGH);
    pros::delay(250);
    drivePID(-3, 20, 500);
    liftToPreset(3, true, 500, 40);
    chassis.turnToHeading(0, 1500,{.maxSpeed = 20});
    drivePID(2, 20, 400);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-3, 50, 500);
    liftToPreset(0, false, 1000, 127);
    chassis.moveToPose(-2.214, 1.123, 90 ,1500, {.forwards = false, .lead=0.2,.maxSpeed = 100}, true);
}
