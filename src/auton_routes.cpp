#include "lemlib/chassis/chassis.hpp"
#include "main.h"
#include "auton_routes.h"
#include "devices.h"
#include "movement.h"
#include "opticalAlign.h"
#include "liftControl.h"
#include "wallReset.h"
#include "pros/device.hpp"
#include "pros/rtos.hpp"
#include <cmath>

// ----------------- AWP Stack ---------------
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

void awpStack(int side){
    // flip toggle
    startRoute(side);
    // preload on alliance goal
    preloadToAllianceGoal(side);
    // yellow pin onto alliance goal
    pickUp(YELLOW_PIN, side);                       // about 43 degrees, passes 16" from our Goal
    scoreOn(ALLIANCE_GOAL, ALLIANCE_STACK_PRESET, side);
    // mid pin onto neutral goal
    pickUp(MID_PIN, side);
    scoreOn(NEUTRAL_GOAL, NEUTRAL_STACK_PRESET, side);   // passes 20" from the Pins on the Autonomous Line
}


// Middle of each Goal for resetOnGoal (if you change CLAW_DIST, these y's move with it)
static const float R_X = 47.015,  R_Y = 23.233;     // alliance goal (R), 16.233 + CLAW_DIST
static const float NR_X = 47.015, NR_Y = -23.233;   // neutral goal (NR)
static const float TOP_X = 23.233, TOP_Y = 47.015;  // top goal (far side alliance goal)
static const float LOADER_X = 68.6, LOADER_Y = 58.8; // Pin in the top loader, guess, check on the field

// ----------------- Vex Skills ---------------
static const uint32_t NR_ML_UNTIL_MS      = 40000;  // don't start another NR matchload trip after this
static const uint32_t WALL_STACK_UNTIL_MS = 49000;  // don't start the wall stack after this
static const uint32_t PARK_UNTIL_MS       = 56000;  // only park if there's still time

// lower one level and let go
static void setDown(int preset){
    liftToPreset(preset == 2 ? 0 : (preset > 0 ? preset - 1 : 0), false, 400, 127);
    clamp.set_value(LOW);
    pros::delay(200);
}

// from R into the top loader and grab
static void loaderFromR(){
    drivePID(-9.4, 100, 800);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(40, 600);
    chassis.turnToHeading(19, 800, {}, false);
    drivePID(20.3, 100, 1500);
    chassis.turnToHeading(90, 800, {}, false);
    drivePID(8.0, 60, 800);
    clamp.set_value(HIGH);
    pros::delay(250);
    resetOnGoal(LOADER_X, LOADER_Y);  // reset off the loader
    chassis.turnToHeading(86, 800, {}, false);
    drivePID(-9.5, 100, 800);
    chassis.turnToHeading(90, 800, {}, false);
}

// from NR up the side into the top loader and grab
static void loaderFromNR(){
    drivePID(-8.7, 100, 800);
    liftToPreset(0, false, 500, 127);
    chassis.turnToHeading(320, 700);
    chassis.turnToHeading(-53, 800, {}, false);
    drivePID(16.8, 100, 1500);
    drivePID(32.0, 100, 1500);
    chassis.turnToHeading(38, 800, {}, false);
    drivePID(31.9, 100, 1800);
    chassis.turnToHeading(90, 800, {}, false);
    drivePID(8.0, 60, 800);
    clamp.set_value(HIGH);
    pros::delay(250);
    resetOnGoal(LOADER_X, LOADER_Y);  // reset off the loader
    chassis.turnToHeading(86, 800, {}, false);
    drivePID(-9.5, 100, 800);
    chassis.turnToHeading(90, 800, {}, false);
}

// from the loader to R
static void placeR(int preset){
    liftToPreset(preset, false, 500, 127);
    chassis.turnToHeading(200, 700);
    chassis.turnToHeading(-170, 800, {}, false);
    drivePID(28.4, 79, 1500);
    chassis.turnToHeading(180, 800, {}, false);
    setDown(preset);
    resetOnGoal(R_X, R_Y);  // reset off R
}

// from the loader down the side to NR
static void placeNR(int preset){
    chassis.turnToHeading(216, 700);
    drivePID(30.4, 100, 1500);
    drivePID(34.0, 100, 1500);
    liftToPreset(preset, false, 500, 127);
    chassis.turnToHeading(123, 800, {}, false);
    drivePID(16.0, 63, 1500);
    chassis.turnToHeading(180, 800, {}, false);
    drivePID(8.0, 60, 800);
    setDown(preset);
    resetOnGoal(NR_X, NR_Y);  // reset off NR
}

void vexSkills(int i){
    uint32_t t0 = pros::millis();
    auto elapsed = [&]() { return pros::millis() - t0; };

    // flip toggle and score preload on R
    chassis.setPose(-62.568, 0, 90);
    liftToPreset(1, false, 500, 127);
    toggle();
    chassis.turnToHeading(121, 800, {}, false);
    drivePID(17.3, 100, 1000);
    chassis.turnToHeading(180, 800, {}, false);
    drivePID(8.0, 60, 800);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(200);
    chassis.setPose(-46.716, -16.458, chassis.getPose().theta);

    // grab corner pin and stack it on R
    drivePID(-12, 100, 1200);
    //resetFromWall(RIGHT_SENSOR);
    chassis.turnToHeading(135, 700, {}, false);
    chassis.moveToPose(-32.823, -15.006, 135, 1500, { .minSpeed = 90, .earlyExitRange = 4}, false);
    grabPin(35, 2000);
    chassis.moveToPose(-26.809, -20.193, 135, 1200, {.lead = 0.2, .maxSpeed = 25}, false);
    waitForGrab();
    liftToPreset(2, false, 500, 127);
    chassis.moveToPose(-40.703, -23.718, 270, 1500, {.lead = 0.4}, false);
    setDown(2);
    drivePID(-10, 100, 800);
    chassis.turnToHeading(225, 800, {}, false);
    chassis.moveToPose(-38.836, -39.893, 225, 1500, { .earlyExitRange = 4}, false);
    grabPin(35, 2000);
    chassis.moveToPose(-42.362, -43.417, 225, 1200, {.lead = 0.2, .maxSpeed = 25}, false);
    liftToPreset(3, false, 500, 127);
    chassis.moveToPose(-47.339, -30.766, 0, 1500, {.lead = 0.4}, false);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    delay(250);
    // back off the goal, turn our back to the left wall and back into it
    drivePID(-6, 100, 600);
    chassis.turnToHeading(90, 800, {}, false);
    drivePID(-12, 100, 900);
    // push slow into the wall so we square up
    left_motors.move(-50);
    right_motors.move(-50);
    pros::delay(400);
    left_motors.move(0);
    right_motors.move(0);
    // back is flat on the wall so we know x and heading
    chassis.setPose(-62.568, chassis.getPose().y, 90);


    // 3 matchloads from the top loader onto R
    for (int preset = 3; preset <= 5; preset++) {
        loaderFromR();
        placeR(preset);
    }

    // matchloads onto the neutral goal while there's time
    int nrLevel = 1;                       // 1st pin goes straight into the goal (preload height)
    bool atNR = false;
    while (nrLevel <= 3 && elapsed() < NR_ML_UNTIL_MS) {
        if (atNR) loaderFromNR(); else loaderFromR();
        placeNR(nrLevel);
        nrLevel++;
        atNR = true;
    }

    // grab the top wall stack and put it on R
    if (atNR && elapsed() < WALL_STACK_UNTIL_MS) {
        drivePID(-12.2, 100, 1000);
        liftToPreset(0, false, 500, 127);
        chassis.turnToHeading(30, 700, {}, false);
        grabPin(60, 1500);
        chassis.moveToPose(61.647, 21.667, 75, 1500, {.lead = 0.2, .maxSpeed = 80}, false);
        waitForGrab();
        chassis.moveToPose(50.0, 4.0, 40, 1200, {.forwards = false, .lead = 0.2}, false);
        chassis.turnToHeading(0, 700);
        liftToPreset(6, false, 500, 127);
        chassis.turnToHeading(-13, 800, {}, false);
        drivePID(12.5, 63, 1500);
        chassis.turnToHeading(0, 800, {}, false);
        setDown(6);                                                                      // R is now 6 high
        resetOnGoal(R_X, R_Y);  // reset off R

        // park in midfield if there's time
        if (elapsed() < PARK_UNTIL_MS) {
            drivePID(-10.2, 100, 800);
            liftToPreset(0, false, 500, 127);
            chassis.turnToHeading(275, 700);
            chassis.turnToHeading(-80, 800, {}, false);
            drivePID(35.7, 79, 1500);
            chassis.turnToHeading(-90, 800, {}, false);
        }
    }
}


// ----------------- Vex Autons ---------------
void left6Pin(int i){
    chassis.setPose(62.568, 0, 270);
    // flip toggle
    toggle();
    liftToPreset(1, true, 500, 127);
    // score preload on alliance goal
    chassis.moveToPose(47.222, 17, 0, 1850, {.lead = 0.5}, false);
    drivePIDAsync(4, 40, 400);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(250);
    waitForDrive();
    // reset x and y off the goal, keep heading
    resetOnGoal(R_X, R_Y);
    // back up and fix x off the wall
    drivePID(-8, 100, 650);
    resetFromWall(RIGHT_SENSOR);
    // grab top wall stack, swing onto it then pull it out
    chassis.turnToHeading(43, 550, {}, false);
    drivePID(11, 100, 1200);
    chassis.swingToHeading(90, DriveSide::RIGHT, 500, {}, false);
    grab();
    drivePID(200, 100, 200);
    left_motors.move(-127);
    pros::delay(350);
    liftToPreset(2, false, 500, 127);
    chassis.swingToHeading(180, DriveSide::LEFT, 300, {}, false);
    chassis.turnToHeading(180, 500, {}, false);
    // score it on the neutral goal
    chassis.moveToPose(47.441, -13.7, 180, 1500, {.lead = 0.2}, false);
    drivePIDAsync(4, 40, 400);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(250);
    waitForDrive();
    // reset x and y off the goal, keep heading
    resetOnGoal(NR_X, NR_Y);
    // grab bottom wall stack, swing onto it then pull it out
    drivePID(-8, 100, 650);
    chassis.turnToHeading(137, 550, {}, false);
    drivePID(11, 100, 1200);
    chassis.swingToHeading(90, DriveSide::LEFT, 500, {}, false);
    grab();
    drivePID(200, 100, 200);
    right_motors.move(-127);
    pros::delay(350);
    liftToPreset(2, false, 500, 127);
    chassis.swingToHeading(0, DriveSide::RIGHT, 300, {}, false);
    chassis.turnToHeading(0, 500, {}, false);
    // score it on the alliance goal
    chassis.moveToPose(47.234, 13.2, 0, 1500, {}, false);
    drivePIDAsync(4, 40, 400);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(250);
    waitForDrive();
    // reset x and y off the goal, keep heading
    resetOnGoal(R_X, R_Y);
    // back up and fix x off the wall
    chassis.moveToPoint(47.234, 6.9, 1000, {.forwards = false}, false);
    resetFromWall(RIGHT_SENSOR);
    // grab line pin
    chassis.turnToHeading(310, 800, {}, false);
    grabPin(60, 1500);
    chassis.moveToPose(28.787, 18.691, 310, 1500, {.lead = 0.2, .maxSpeed = 80}, false);
    waitForGrab();
    // score it on the top goal
    liftToPreset(2, false, 500, 127);
    chassis.moveToPose(23.8, 36.3, 0, 1500, {.lead = 0.2}, false);
    drivePIDAsync(4, 40, 400);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(250);
    waitForDrive();
    // reset x and y off the goal, keep heading
    resetOnGoal(TOP_X, TOP_Y);
    // grab corner pin
    chassis.moveToPoint(23.8, 28.9, 1000, {.forwards = false}, false);
    chassis.turnToHeading(60, 800, {}, false);
    grabPin(60, 1500);
    chassis.moveToPose(41.842, 42.78, 45, 1500, {.lead = 0.2, .maxSpeed = 80}, false);
    waitForGrab();
    // stack it 3 high on the alliance goal
    liftToPreset(3, false, 500, 127);
    chassis.moveToPose(47.0, 33.5, 180, 1500, {.lead = 0.4}, false);
    drivePIDAsync(4, 40, 400);
    liftToPreset(2, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(250);
    waitForDrive();
    // reset x and y off the goal, keep heading
    resetOnGoal(R_X, R_Y);
    // back off
    drivePID(-6, 70, 500);
}

void close4Pin(int i){
    chassis.setPose(62.568, 0, 270);
    // flip toggle and score preload on alliance goal
    toggle();
    liftToPreset(1, true, 500, 127);
    chassis.turnToHeading(-48, 800, {}, false);
    drivePID(17, 100, 1300);
    chassis.turnToHeading(0, 400, {}, false);
    drivePID(7.4, 60, 800);
    liftToPreset(0, false, 500, 100);
    clamp.set_value(LOW);
    pros::delay(250);
    chassis.setPose(47.015, 16.233, chassis.getPose().theta);
    // back up and grab line pin
    drivePID(-15.5, 80, 1000);
    //resetFromWall(RIGHT_SENSOR);
    chassis.turnToHeading(180, 800);
    /*drivePID(16, 80, 1100);
    grabPin(35, 2000);
    chassis.moveToPose(25.522, 18.27, -45, 1500, {.lead = 0.1, .maxSpeed = 30}, false);
    // score it on the alliance goal
    liftToPreset(2, false, 600, 127);
    chassis.turnToHeading(70, 800);
    drivePID(19.4, 50, 1500);
    clamp.set_value(LOW);
    liftToPreset(0, false, 500, 100);
    pros::delay(250);
    // back up and grab corner pin
    chassis.turnToHeading(90, 800);
    drivePID(-13.5, 80, 1300);
    chassis.turnToHeading(45 , 800);
    drivePID(18, 80, 1500);
    grabPin(35, 2500);
    chassis.moveToPose(43.282, 44.021, 45, 1500, {.lead = 0.1, .maxSpeed = 30}, false);
    // stack it 3 high on the alliance goal
    liftToPreset(3, false, 1000, 127);
    chassis.turnToHeading(160, 800);
    drivePID(23, 60, 1300);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(250);
*/
}

// Same as close 4 pin but on the far side (flipped across the corner)
void far4Pin(int i){
    chassis.setPose(1.8, 62.868, 180);
    // flip toggle and score preload on alliance goal
    toggle();
    liftToPreset(1, true, 500, 127);
    chassis.turnToHeading(138, 800, {}, false);
    drivePID(17, 100, 1000);
    chassis.turnToHeading(90, 400, {}, false);
    drivePID(7.4, 60, 800);
    liftToPreset(0, false, 500, 100);
    clamp.set_value(LOW);
    pros::delay(250);
    chassis.setPose(18.162, 47.637, chassis.getPose().theta);
    // back up and grab line pin
    // grab bottom wall stack, swing onto it then pull it out
    drivePID(-10.5, 100, 650);
    chassis.turnToHeading(43, 550, {}, false);
    drivePID(17, 100, 1200);
    chassis.swingToHeading(0, DriveSide::LEFT, 600, {}, false);
    grab();
    drivePID(200, 250, 100);
    right_motors.move(-100);
    pros::delay(350);
    liftToPreset(2, false, 500, 127);
    chassis.swingToHeading(-90, DriveSide::LEFT, 300, {}, false);
    chassis.turnToHeading(-90, 500, {}, false);
    // score it on the alliance goal
    liftToPreset(2, false, 500, 127);
    chassis.moveToPoint(-16, 46.6, 2000, {.maxSpeed=80}, false);
    pros::delay(250);
    liftToPreset(0, false, 800, 100);
    clamp.set_value(LOW);
    delay(250);
    drivePID(-7.5, 100, 650);
    // grab top wall stack, swing onto it then pull it out
    chassis.turnToHeading(-43, 550, {}, false);
    drivePID(14, 100, 1200);
    chassis.swingToHeading(90, DriveSide::RIGHT, 500, {}, false);
    grab();
    drivePID(200, 100, 200);
    left_motors.move(-100);
    pros::delay(350);
    liftToPreset(2, false, 500, 127);
    chassis.swingToHeading(90, DriveSide::LEFT, 300, {}, false);
    chassis.turnToHeading(90, 500, {}, false);
    chassis.moveToPoint(-17.062, -47.289, 2000, {}, false);
    liftToPreset(0, false, 800, 100);
    clamp.set_value(LOW);
    delay(250);
    
}

void redLoaderSideOneGoal(int i){
    chassis.setPose(0,0,0);
    // bump the toggle
    drivePID(4, 100, 600);
    drivePID(-7, 100, 600);
    drivePID(4, 100, 600);
    drivePID(-7, 100, 600);
    // score preload on the goal
    liftToPreset(3,false, 1000, 127);
   // drivePID(12, 127, 1500);
    //chassis.turnToHeading(90, 500);
    //drivePID(16.3, 100, 1500);
    chassis.turnToHeading(26, 800, {}, false);
    drivePID(22.7, 100, 1800);
    chassis.turnToHeading(90, 800, {}, false);
    drivePID(8.0, 60, 800);
    drivePID(3.8, 100, 600);
    liftToPreset(2, true, 400, 80);
    //pros::delay(250);
    clamp.set_value(LOW);
    pros::delay(250);
    // back up and grab the next pin
    drivePID(-6, 60, 600);
    liftToPreset(0, true, 500, 127);
    chassis.turnToHeading(138, 500);
    drivePID(13, 50, 1700);
    chassis.swingToHeading(180, DriveSide::RIGHT, 1300, {}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    // stack it on the goal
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
    // back off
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
    // bump the toggle
    drivePID(4, 100, 600);
    drivePID(-7, 100, 600);
    drivePID(4, 100, 600);
    drivePID(-7, 100, 600);
    // score preload on the goal
    liftToPreset(2,false, 1000, 127);
   // drivePID(12, 127, 1500);
    //chassis.turnToHeading(90, 500);
    //drivePID(16.3, 100, 1500);
    chassis.turnToHeading(-26, 800, {}, false);
    drivePID(23.1, 100, 1800);
    chassis.turnToHeading(-90, 800, {}, false);
    drivePID(8.0, 60, 800);
    drivePID(3.8, 100, 600);
    liftToPreset(1, true, 400, 80);
    //pros::delay(250);
    clamp.set_value(LOW);
    pros::delay(250);
    // back up and grab the next pin
    drivePID(-6, 60, 600);
    liftToPreset(0, true, 500, 127);
    chassis.turnToHeading(-140, 500);
    drivePID(15, 50, 1700);
    chassis.swingToHeading(180, DriveSide::RIGHT, 1300, {}, false);
    clamp.set_value(HIGH);
    pros::delay(250);
    // stack it on the goal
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
    // back off and drive to the other side
    drivePID(-6, 100, 500);
    chassis.turnToHeading(-30, 500);
    drivePID(24, 100, 1000);
    chassis.turnToHeading(-135, 500);
    drivePID(90, 100, 1000);
}

void loaderSide2Goal(int i){
    chassis.setPose(0,0,0);
    // flip toggle
    toggle();
    // score preload on the first goal
    liftToPreset(1, false, 1000, 127);
    drivePID(16, 100, 1000);
    chassis.turnToHeading(90, 500);
    drivePID(15.5, 100, 1000);
    clamp.set_value(LOW);
    pros::delay(250);
    // back off and grab a pin
    drivePID(-5, 60, 600);
    liftToPreset(0, false, 1000, 100);
    chassis.turnToHeading(150, 500);
    chassis.turnToHeading(-171, 800, {}, false);
    drivePID(39.8, 79, 1500);
    chassis.turnToHeading(180, 800, {}, false);
    drivePID(2, 20, 500);
    clamp.set_value(HIGH);
    pros::delay(250);
    // stack it
    liftToPreset(2, true, 1000, 80);
    drivePID(-3, 20, 500);
    chassis.turnToHeading(0, 500, {.maxSpeed = 40});
    drivePID(5, 50, 800);
    clamp.set_value(LOW);
    pros::delay(250);
    // back off and grab the next pin
    drivePID(-5, 127, 500);
    liftToPreset(0, false, 1000, 100);
    chassis.turnToHeading(130, 800, {}, false);
    drivePID(-36.8, 79, 1500);
    chassis.turnToHeading(180, 800, {}, false);
    drivePID(4, 20, 500);
    clamp.set_value(HIGH);
    pros::delay(250);
    drivePID(-3, 20, 500);
    // stack it
    liftToPreset(3, true, 500, 40);
    chassis.turnToHeading(0, 1500,{.maxSpeed = 20});
    drivePID(2, 20, 400);
    clamp.set_value(LOW);
    pros::delay(250);
    // back away
    drivePID(-3, 50, 500);
    liftToPreset(0, false, 1000, 127);
    chassis.turnToHeading(-95, 800, {}, false);
    drivePID(-21.7, 79, 1500);
    chassis.turnToHeading(90, 800, {}, false);
}

void threecup1goal(int i){
    chassis.setPose(0, 0, 0);
    // back into the goal and drop the preload
    drivePID(-2, 60, 500);
    liftToPreset(1, false, 1000, 127);
    chassis.turnToHeading(24, 800, {}, false);
    drivePID(-56.8, 79, 3000);
    chassis.turnToHeading(0, 800, {}, false);
    clamp.set_value(LOW);
    pros::delay(250);
    // grab a cup
    drivePID(-2, 100, 1000);
    liftToPreset(0, false, 1000, 127);
    chassis.turnToHeading(180, 500);
    drivePID(2, 20, 500);
    clamp.set_value(HIGH);
    pros::delay(250);
    // stack it
    drivePID(-2, 50, 1000);
    chassis.turnToHeading(0, 500, {.maxSpeed = 30});
    liftToPreset(2, true, 1000, 70);
    drivePID(2, 30, 500);
    clamp.set_value(LOW);
    pros::delay(250);
    // grab the next cup
    drivePID(-2, 90, 500);
    liftToPreset(0, false, 1000);
    chassis.turnToHeading(100, 800, {}, false);
    drivePID(-13.1, 79, 3000);
    chassis.turnToHeading(-60, 800, {}, false);
    drivePID(6, 30, 1000);
    clamp.set_value(HIGH);
    pros::delay(250);
    // stack it
    liftToPreset(3, false, 2000, 40);
    chassis.turnToHeading(75, 800, {}, false);
    drivePID(11.9, 24, 2000);
    chassis.turnToHeading(90, 800, {}, false);
    clamp.set_value(LOW);
    pros::delay(250);
    // grab the last cup
    drivePID(-5, 30, 500);
    liftToPreset(0, false, 1000, 127);
    chassis.turnToHeading(-90, 500);
    chassis.turnToHeading(-26, 800, {}, false);
    drivePID(9.1, 100, 2000);
    chassis.turnToHeading(45, 800, {}, false);
    drivePID(8.0, 60, 800);
    drivePID(5, 20, 700);
    clamp.set_value(HIGH);
    pros::delay(250);
    // stack it
    liftToPreset(3, false, 2000, 40);
    chassis.turnToHeading(109, 800, {}, false);
    drivePID(6.9, 31, 5000);
    chassis.turnToHeading(180, 800, {}, false);
    drivePID(8.0, 31, 800);
    clamp.set_value(LOW);
    pros::delay(250);
    drivePID(-3, 10, 500);
    liftToPreset(0, false, 1000, 127);
}

// ----------------- Testing ---------------
void PIDTesting(int i){
    chassis.setPose(0, 0, 0);
    chassis.moveToPose(0, 24, 0, 2250);
    chassis.turnToHeading(90, 500);
    chassis.moveToPose(24, 24, 90, 2250);
}

// put the robot at x 46.9 facing 0, right side to the starting wall
// line 0 = claw sensor, line 1 should say x = 46.9
void wallTest(int i){
    chassis.setPose(46.9, 9.2, 0);
    while (true) {
        distanceDebug();
        pros::delay(200);
    }
}
