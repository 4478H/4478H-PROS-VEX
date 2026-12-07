#ifndef AUTON_ROUTES_H
#define AUTON_ROUTES_H

// Every route takes one int so the selector can call them all the same way
// awpStack: side = 1 for Quadrant 1 (Alliance Station wall), -1 for Quadrant 2 (side wall)
// every other route ignores it

// ---------------- Vex Autons ----------------
void awpStack(int side);
void left6Pin(int i);
void close4Pin(int i);
void far4Pin(int i);
void redLoaderSideOneGoal(int i);
void leftSideOneGoal(int i);
void loaderSide2Goal(int i);
void threecup1goal(int i);
void vexSkills(int i);

// ---------------- RECF Autons ----------------
void left3Pin(int i);
void right3Pin(int i);
void left3PinMidRush(int i);
void leftAlliance(int i);
void skills(int i);

// ---------------- Testing ----------------
void PIDTesting(int i);
void wallTest(int i);

#endif // AUTON_ROUTES_H
