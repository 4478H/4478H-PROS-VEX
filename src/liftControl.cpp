#include "liftControl.h"
#include "devices.h"
#include <cmath>
#include <algorithm>

using namespace pros;

// Speeds, out of 127
static const int LIFT_UP_SPEED = 95;
static const int LIFT_DOWN_SPEED = 95;

// Preset heights in encoder degrees, index 0 is the bottom
// TUNE: re-measure these on the cascade
static const double LIFT_PRESETS[] = {0, 600, 1000, 1500, 2000, 2500, 3000, 3500, 4000};
static const int LIFT_PRESET_COUNT = sizeof(LIFT_PRESETS) / sizeof(LIFT_PRESETS[0]);

// Turns a 0-127 speed into motor rpm (green cartridge = 200 rpm max)
static int toRpm(int speed) {
    return std::clamp(speed, 0, 127) * 200 / 127;
}

void initLift() {
    // Hold in place when stopped so the lift doesn't fall
    Lift.set_brake_mode_all(E_MOTOR_BRAKE_HOLD);
    // The lift must be all the way down when the program starts, this is 0
    Lift.tare_position_all();
}

void handleLift() {
    static bool wasMoving = false;

    if (controller.get_digital(E_CONTROLLER_DIGITAL_R1)) {
        // Hold R1: go up
        Lift.move(LIFT_UP_SPEED);
        wasMoving = true;
    } else if (controller.get_digital(E_CONTROLLER_DIGITAL_R2)) {
        // Hold R2: go down
        Lift.move(-LIFT_DOWN_SPEED);
        wasMoving = true;
    } else if (wasMoving) {
        // Button let go: stop and hold there
        Lift.brake();
        wasMoving = false;
    }

    // L2: send the lift back to 0
    if (controller.get_digital_new_press(E_CONTROLLER_DIGITAL_DOWN)) {
        liftToZero();
    }
}

void liftToZero() {
    Lift.move_absolute(0, 200);
}

void liftToPosition(double target, int timeoutMs, int maxSpeed) {
    Lift.move_absolute(target, toRpm(maxSpeed));

    // Wait until it gets there, or give up after timeoutMs
    uint32_t start = millis();
    while (millis() - start < (uint32_t)timeoutMs) {
        if (fabs(target - getLiftPosition()) < 5) break;
        delay(10);
    }
}

void liftToPreset(int preset, bool waitUntilDone, int timeoutMs, int maxSpeed) {
    if (preset < 0 || preset >= LIFT_PRESET_COUNT) return;

    if (waitUntilDone) {
        liftToPosition(LIFT_PRESETS[preset], timeoutMs, maxSpeed);
    } else {
        // Start it moving and keep going, the motors finish the move on their own
        Lift.move_absolute(LIFT_PRESETS[preset], toRpm(maxSpeed));
    }
}

void bumpLift(double amount) {
    Lift.move_absolute(getLiftPosition() + amount, 200);
}

double getLiftPosition() {
    return (liftLeft.get_position() + liftRight.get_position()) / 2.0;
}
