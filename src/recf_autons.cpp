#include "lemlib/chassis/chassis.hpp"
#include "main.h"
#include "recf_autons.h"
#include "devices.h"
#include "movement.h"
#include "opticalAlign.h"
#include "liftControl.h"
#include "wallReset.h"
#include "pros/device.hpp"
#include "pros/rtos.hpp"
#include <cmath>



// Starts on the goal right after scoring the preload pin (clamp open).
// Each loop: back off goal, grab a pin from pickup, come back and score it.
// Scores on `startPreset` first, then goes up one preset each time
// (startPreset, startPreset + 1, ...). Lift goes to preset 0 to grab.
void scoreAllianceLeft(int repeats, int startPreset){
    chassis.setPose(-46.5, 31, 180);

    for (int n = 0; n < repeats; n++) {
        int scorePreset = startPreset + n;

        // ---- BACK OFF GOAL ----
        drivePID(-26, 90, 1500);
        chassis.turnToHeading(270, 850, {}, false);

        // ---- GRAB ----
        //grabPin(45, 1500);
        drivePID(15, 100, 1200);
        grab();
        // ---- GO SCORE ----
        drivePID(-15, 90, 1500);
        liftToPreset(scorePreset, false, 500, 127); // raise while driving to score
        chassis.turnToHeading(180, 850, {}, false);
        drivePID(28, 90, 1500);
        liftToPreset(0, false, 500, 127);
        clamp.set_value(LOW);               // release
        pros::delay(150);
    }
}void scoreAllianceLeftSkills(int repeats, int startPreset){


    for (int n = 0; n < repeats; n++) {
        int scorePreset = startPreset + n;
        chassis.setPose(-48, 31, 180);
        // ---- BACK OFF GOAL ----
        drivePID(-35, 60, 1800);
        chassis.setPose(-46.5, 63, chassis.getPose().theta);
        pros::delay(50);

        // ---- GRAB ----
        grabPin(17, 1500);
        //drivePID(15, 75, 1200);
        chassis.moveToPose(-64, 57, 270, 1500, {.lead=0.2}, false);
        //grab();
        pros::delay(150);
        chassis.setPose(-64, 57, chassis.getPose().theta);
        // ---- GO SCORE ----
        drivePID(-15, 60, 1500);
        liftToPreset(scorePreset, false, 500, 127); // raise while driving to score
        chassis.turnToHeading(180, 850, {}, false);
        //drivePID(28, 60, 1500);
        chassis.moveToPose(-47, 29, 180, 2000, {.lead=0.2}, false);
        liftToPreset(0, false, 500, 100);
        clamp.set_value(LOW);               // release
        pros::delay(150);
    }
}
void scoreAllianceRight(int repeats, int startPreset){
    chassis.setPose(-46.5, -31, 0);
    
    for(int n = 0; n < repeats; n++) {
        int scorePreset = startPreset + n;

        // ---- BACK OFF GOAL ----
        drivePID(-27.5, 100, 1500);
        chassis.turnToHeading(-90, 800, {}, false);

        // ---- GRAB ----
        drivePID(14.8, 100, 1500);
        grabPin(45, 1500);
        pros::delay(150);

        // ---- GO SCORE ----
        drivePID(-14.8, 100, 1500);
        chassis.turnToHeading(0, 800, {}, false);
        liftToPreset(scorePreset, false, 500, 127); // raise while driving to score
        drivePID(28, 100, 1500);
        liftToPreset(0, false, 500, 127);
        clamp.set_value(LOW);               // release
        pros::delay(250);
    }
}

// ----------------- RECF Autons ---------------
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

void leftAlliance(int i){
    chassis.setPose(-62.5, 49, 270);
    drivePID(-16.4, 100, 800);
    liftToPreset(1, false, 500, 127);
    chassis.turnToHeading(180,700);
    drivePID(19.8, 100, 1500);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(200);
    scoreAllianceLeft(4,2);
}

// Same cycle as scoreAllianceLeft, but the two turn-in-place stops are
// replaced with curves (the robot turns while it drives).
// Old cycle: back, TURN, fwd, back, TURN, fwd  (6 stops)
// New cycle: back+curve, fwd, back, fwd+curve  (4 stops)
// The pose is reset every time the robot is on the goal so odom drift
// can't build up across cycles; only the two curves use odom.
// All the x/y numbers below are starting guesses, tune them on the field.
void scoreAllianceLeftArc(int repeats, int startPreset){
    for (int n = 0; n < repeats; n++) {
        int scorePreset = startPreset + n;

        // Robot is on the goal: reset x/y here, keep the IMU heading
        chassis.setPose(-46.5, 31, chassis.getPose().theta);

        // ---- BACK OFF GOAL + CURVE ----
        // Reverses away from the goal and curves so it ends facing the pickup (270)
        chassis.moveToPose(-38, 57, 270, 1500, {.forwards = false, .lead = 0.4}, false);

        // ---- GRAB ----
        drivePID(23, 100, 1200);            // -38 -> -61, same pickup spot as before
        clamp.set_value(HIGH);              // grab

        // ---- BACK OUT ----
        drivePID(-24.5, 100, 1200);         // -61 -> -36.5
        liftToPreset(scorePreset, false, 500, 127); // raise while driving to score

        // ---- CURVE ONTO GOAL ----
        // minSpeed + earlyExitRange: doesn't stop at the end of the curve,
        // rolls straight into the last push onto the goal
        chassis.moveToPose(-46.5, 37, 180, 1500, {.lead = 0.4, .minSpeed = 60, .earlyExitRange = 2}, false);
        drivePID(7.5, 90, 800);             // push in, ends at the same spot as the old routine
        liftToPreset(0, false, 500, 127);
        clamp.set_value(LOW);               // release
    }
}

// leftAlliance, but cycles with scoreAllianceLeftArc
void leftAlliance2(int i){
    chassis.setPose(-62.5, 49, 270);
    drivePID(-16, 100, 800);
    liftToPreset(1, false, 500, 127);
    chassis.turnToHeading(180, 800, {}, false); // false = wait for the turn to finish before driving
    drivePID(20, 100, 1500);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(50);
    scoreAllianceLeftArc(4, 2);
}

void rightAlliance(int i){
    chassis.setPose(-62.5, -49, 270);
    drivePID(-15.5, 100, 1000);
    chassis.turnToHeading(0,900);
    liftToPreset(1, false, 500, 127);
    drivePID(16, 100, 1500);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(250);
    scoreAllianceRight(4,1);
}

// Mirror of scoreAllianceLeftArc for the right side (y and headings flipped).
// Distances follow scoreAllianceRight: backs off 27.5 to y = -58.5,
// pickup is 23 further at x = -61, score push ends back at y = -31.
// All the x/y numbers below are starting guesses, tune them on the field.
void scoreAllianceRightArc(int repeats, int startPreset){
    for (int n = 0; n < repeats; n++) {
        int scorePreset = startPreset + n;

        // Robot is on the goal: reset x/y here, keep the IMU heading
        chassis.setPose(-46.5, -31, chassis.getPose().theta);

        // ---- BACK OFF GOAL + CURVE ----
        // Reverses away from the goal and curves so it ends facing the pickup (270)
        chassis.moveToPose(-38, -58.5, 270, 1500, {.forwards = false, .lead = 0.4}, false);

        // ---- GRAB ----
        drivePID(23, 100, 1200);            // -38 -> -61, same pickup spot as before
        clamp.set_value(HIGH);              // grab
        pros::delay(300);

        // ---- BACK OUT ----
        drivePID(-24.5, 100, 1200);         // -61 -> -36.5
        liftToPreset(scorePreset, false, 500, 127); // raise while driving to score

        // ---- CURVE ONTO GOAL ----
        chassis.moveToPose(-46.5, -37, 0, 1500, {.lead = 0.4, .minSpeed = 60, .earlyExitRange = 2}, false);
        drivePID(6, 90, 800);               // push in, ends at y = -31 like the old routine
        liftToPreset(0, false, 500, 127);
        clamp.set_value(LOW);               // release
        pros::delay(250);
    }
}

// rightAlliance, but cycles with scoreAllianceRightArc
void rightAlliance2(int i){
    chassis.setPose(-62.5, -49, 270);
    drivePID(-16, 100, 1000);
    chassis.turnToHeading(0, 800, {}, false); // false = wait for the turn to finish before driving
    liftToPreset(1, false, 500, 127);
    drivePID(16, 100, 1000);
    liftToPreset(0, false, 500, 127);
    clamp.set_value(LOW);
    pros::delay(250);
    scoreAllianceRightArc(4, 1);
}
void scoreMid(int repeats, int startPreset){


    for (int n = 0; n < repeats; n++) {
        int scorePreset = startPreset + n;
        chassis.setPose(-64, 57, chassis.getPose().theta);
        // ---- GO SCORE ----
        drivePID(-31, 60, 1500);
        liftToPreset(scorePreset, false, 500, 127); // raise while driving to score
        chassis.turnToHeading(150, 850, {}, false);
        //drivePID(28, 60, 1500);
        chassis.moveToPose(-4.2, 7.5, 150, 3500, {.lead=0.2}, false);
        liftToPreset(1, false, 500, 100);
        clamp.set_value(LOW);               // release
        pros::delay(150);
        drivePID(-10, 60, 1500);
        liftToPreset(0, false, 500, 127);
        chassis.turnToHeading(-20, 850, {}, false);
        grabPin(17, 10000);
        chassis.moveToPose(-46.5, 57, -20, 3500, {.lead=0.2}, false);
        chassis.turnToHeading(270, 850, {}, false);
        chassis.moveToPose(-64, 57, 270, 3500, {.lead=0.2}, false);
    }
}
void skills(int i){
    chassis.setPose(-62.5, 49, 270);
    drivePID(-14.3, 85, 800);
    liftToPreset(1, false, 500, 127);
    chassis.turnToHeading(180, 800, {}, false); // false = wait for the turn to finish before driving
    drivePID(18.3, 70, 1500);
    liftToPreset(0, true, 500, 90);
    clamp.set_value(LOW);
    pros::delay(150);

    scoreAllianceLeftSkills(5, 2);
    chassis.setPose(-48, 31, 180);
    // ---- BACK OFF GOAL ----
    drivePID(-35, 60, 1800);
    chassis.setPose(-46.5, 63, chassis.getPose().theta);
    pros::delay(50);

    // ---- GRAB ----
    grabPin(17, 1500);
    //drivePID(15, 75, 1200);
    chassis.moveToPose(-64, 57, 270, 1500, {.lead=0.2}, false);
    //grab();
    pros::delay(150);
    chassis.setPose(-64, 57, chassis.getPose().theta);
    scoreMid(2, 3);
}

