#ifndef __LIFT_CONTROL__
#define __LIFT_CONTROL__

#include "devices.h"

// Call once in initialize(), the lift must be all the way down
extern void initLift();

// Call every loop in opcontrol
// Hold R1 = up, hold R2 = down, let go = stop and hold, L2 = go to 0
extern void handleLift();

// Moves the lift back down to 0
extern void liftToZero();

// Autonomous moves, heights are in encoder degrees
// maxSpeed is out of 127
extern void liftToPosition(double target, int timeoutMs = 2000, int maxSpeed = 127);
extern void liftToPreset(int preset, bool waitUntilDone = true, int timeoutMs = 2000, int maxSpeed = 127);

// Raises the lift this many degrees from where it is now
extern void bumpLift(double amount);

// Current lift height in encoder degrees
extern double getLiftPosition();

#endif
