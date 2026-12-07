#pragma once

// Fixes LemLib's x or y using the right distance sensor and the field walls.
// Settings (offsets, wall distance) live in wallReset.cpp

#include "main.h"

// One distance sensor and where it sits on the robot.
//   right   = inches from the tracking center to the sensor, sideways  (+ = right side, - = left side)
//   forward = inches from the tracking center to the sensor, front/back (+ = toward the front)
//   beam    = which way it points, relative to the robot's front (-90 = straight left, +90 = straight right)
struct DistMount {
    pros::Distance* sensor;
    double right;
    double forward;
    double beam;
};

extern const DistMount RIGHT_SENSOR;

// Fixes ONE coordinate (x or y) from whichever wall this sensor is pointing at.
// Only call it while the robot is stopped, square to a wall less than ~40" away.
// Returns false and changes nothing if the reading looks wrong (no reading, too far,
// not pointing at a wall, or the correction is bigger than maxCorrection, which usually
// means the beam hit a pin or cup instead of the wall).
// Only use it in routes that start with a FIELD setPose (like left6Pin), not setPose(0,0,0).
bool resetFromWall(const DistMount& m, double maxCorrection = 4.0);

// line 0 claw sensor, line 1 right sensor, line 2 odom
// Doesn't change the pose.
void distanceDebug();
