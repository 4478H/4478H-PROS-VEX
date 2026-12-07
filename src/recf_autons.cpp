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

