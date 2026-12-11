#include "movement.h"
#include "devices.h"
#include "liftControl.h"
#include "auton_selector.h"
#include <algorithm>
#include <atomic>
#include <cmath>

// ---------------- Intake ----------------

void Intake(double direction)
{
    bottomStage.move(direction * 127);
    topStage.move(direction * 127);
}

void scoreMid()
{
    bottomStage.move(127);
    topStage.move(-80);
}

void load()
{
    bottomStage.move(80);
}

void stopIntake()
{
    bottomStage.set_brake_mode(MOTOR_BRAKE_HOLD);
    topStage.set_brake_mode(MOTOR_BRAKE_HOLD);
    bottomStage.brake();
    topStage.brake();
}

void outake(int time)
{
    bottomStage.move(-127);
    topStage.move(-80);
    pros::delay(time);
}

void outakeSkills(int time)
{
    bottomStage.move(-50);
    topStage.move(-10);
    pros::delay(time);
}

void scoreMidSkills()
{
    bottomStage.set_brake_mode(MOTOR_BRAKE_HOLD);
    topStage.set_brake_mode(MOTOR_BRAKE_HOLD);
    bottomStage.move(100);
    topStage.move(-30);
}

// Improved slew rate limiting for smoother control
double slewStep = 30.0;  // Increased for better responsiveness
double slewRate = 0.5; // Maximum change per iteration (15% of difference)

double slew(double val, double fwdVal)
{
    static double prevVal = 0;
    static double prevFwdVal = 0;

    // Reset slew if target direction changes significantly
    if ((fwdVal >= 0 && prevFwdVal < 0) || (fwdVal < 0 && prevFwdVal >= 0))
    {
        prevVal = 0;
    }
    prevFwdVal = fwdVal;

    // Calculate the difference between target and current
    double difference = val - prevVal;

    // If difference is small, just return the target
    if (fabs(difference) < 0.5)
    {
        prevVal = val;
        return val;
    }

    // Calculate slew rate based on difference (adaptive)
    double currentSlewStep = slewStep + (fabs(difference) * slewRate);

    // Apply slew rate limiting
    if (difference > 0)
    {
        // Positive direction
        if (prevVal + currentSlewStep < val)
        {
            prevVal += currentSlewStep;
        }
        else
        {
            prevVal = val;
        }
    }
    else
    {
        // Negative direction
        if (prevVal - currentSlewStep > val)
        {
            prevVal -= currentSlewStep;
        }
        else
        {
            prevVal = val;
        }
    }

    return prevVal;
}

// Drive PID gains (made global for monitoring)
double drive_kP = 0.13; 
double drive_kI = 0.00; 
double drive_kD = 0.53;

// Heading hold for drivePID: keeps the robot pointed the way it started so it doesn't drift
// TUNE: motor power added per degree off. Too low = still drifts, too high = wiggles side to side
// Set to 0 to turn heading hold off
double drive_heading_kP = 2.0;
// TUNE: most motor power the heading correction can add or take away from a side
const double HEADING_MAX_CORRECTION = 30.0;

void drivePID(double fwdVal, double maxSpeedPercent, double timeout)
{
    
    double kP = drive_kP; 
    double kI = drive_kI; 
    double kD = drive_kD; 

    const double diameter = 2.75;
    const double pi = 3.14159;
    const double outputGear = 48;
    const double inputGear = 36;

    double num = fwdVal;                                       // leave this one alone
    double denom = (diameter * pi) * (inputGear / outputGear); // leave this one alone
    double target = (num / denom) * 360;                       // leave this one alone
    
    // Remember where each motor starts instead of taring, LemLib uses these
    // same encoders for odometry and taring them makes its x and y jump back
    const double startBackLeft = mBackLeft.get_position();
    const double startMidLeft = mMidLeft.get_position();
    const double startBackRight = mBackRight.get_position();
    const double startMidRight = mMidRight.get_position();

    // Heading to hold for the whole drive. get_rotation() doesn't wrap at 360 so
    // the math works even if we start near 0/360. If the IMU is unplugged or still
    // calibrating it gives back infinity, then heading hold is skipped and it drives like before
    const double startHeading = imu.get_rotation();
    const bool useHeading = std::isfinite(startHeading) && drive_heading_kP != 0;

    double startTime = pros::millis();
    double error = 0;
    double prevError = 0;
    double integral = 0;
    
    // Dynamic goal tracking (proportional to distance)
    const double pollingRate = 20; // ms - consistent with sister team
    
    // Exit conditions: position error only (degrees)
    const double errorThreshold = 20.0; // degrees - position threshold (~0.35 in of travel, was 6 = ~0.1 in)
    int inGoal = 0;
    const int goalsNeeded = 1; // Only need 1 iteration when conditions are met for faster exit
    
    // Clamp and convert maxSpeedPercent (0-100) -> max motor units (0-127)
    if (maxSpeedPercent < 0)
        maxSpeedPercent = 0;
    if (maxSpeedPercent > 100)
        maxSpeedPercent = 100;
    double maxMotor = (maxSpeedPercent / 100.0) * 127.0;

    bool hasMoved = false; // Track if robot has started moving (prevent immediate exit)
    
    while (inGoal < goalsNeeded)
    {
        // Use the MEDIAN of all 4 drivetrain motor positions for robustness
        double positions[4] = {
            mBackLeft.get_position() - startBackLeft, mMidLeft.get_position() - startMidLeft,
            mBackRight.get_position() - startBackRight, mMidRight.get_position() - startMidRight
        };
        // sort to find middle two for even count (4): indices 1 and 2
        std::sort(positions, positions + 4);
        double medianPos = (positions[1] + positions[2]) / 2.0;
        double processVariable = medianPos * 360;
        
        error = target - processVariable;
        
        // Track if robot has moved significantly OR is close to target (prevents immediate exit at start)
        // For small movements, check if we're close to target instead of requiring large movement
        // Also check if enough time has passed (prevents false exits at start)
        if (fabs(processVariable) > 20 || fabs(error) < errorThreshold * 2 || (pros::millis() - startTime) > 100) {
            hasMoved = true;
        }

        // Proportional term
        double P = error * kP;
        
        // Integral term with anti-windup 
        integral += error;
        double I = integral * kI;
        I = std::clamp(I, -50.0, 50.0); // Clamp integral contribution
        
        // Derivative term 
        double D = ((error - prevError) / pollingRate) * kD;
        
        // Calculate total PID output
        double motorPower = P + I + D;
        
        // Apply slew only at start for smooth acceleration
        if ((pros::millis() - startTime) < 300) {
            motorPower = slew(motorPower, fwdVal);
        }
        
        // Clamp output
        motorPower = std::clamp(motorPower, -maxMotor, maxMotor);

        // Heading hold: if the robot has turned right (rotation went up) the error is negative,
        // so the left side slows and the right side speeds up to steer back left.
        // This works the same driving forwards and backwards
        double headingCorrection = 0;
        if (useHeading)
        {
            double currentHeading = imu.get_rotation();
            if (std::isfinite(currentHeading))
            {
                double headingError = startHeading - currentHeading;
                headingCorrection = std::clamp(headingError * drive_heading_kP,
                                               -HEADING_MAX_CORRECTION, HEADING_MAX_CORRECTION);
            }
        }

        // Move motors (each side capped at full power)
        double leftPower = std::clamp(motorPower + headingCorrection, -127.0, 127.0);
        double rightPower = std::clamp(motorPower - headingCorrection, -127.0, 127.0);
        left_motors.move(leftPower);
        right_motors.move(rightPower);

        // Fast exit condition: position error is small AND robot has moved
        // This allows immediate exit when robot has reached the target
        if (hasMoved && fabs(error) < errorThreshold)
        {
            inGoal++;
            // Exit immediately once condition is met (no need to wait for multiple iterations)
            if (inGoal >= goalsNeeded) {
                break;
            }
        }
        else
        {
            inGoal = 0; // Reset if conditions not met
        }

        // Timeout safety - break immediately if timeout reached
        if ((pros::millis() - startTime) >= timeout)
        {
            break;
        }

        prevError = error;
        
        // Consistent polling rate
        pros::delay(pollingRate);
    }
    
    // Stop motors once goal is reached
    left_motors.brake();
    right_motors.brake();
}

// True while a drivePIDAsync move is running in the background
std::atomic<bool> driveRunning(false);

void waitForDrive()
{
    while (driveRunning)
    {
        pros::delay(10);
    }
}

void drivePIDAsync(double fwdVal, double maxSpeedPercent, double timeout, bool waitUntilDone)
{
    // Don't let two drive loops fight over the motors,
    // finish the last background drive before starting a new one
    waitForDrive();

    if (waitUntilDone)
    {
        drivePID(fwdVal, maxSpeedPercent, timeout);
    }
    else
    {
        // run the drive in its own task so the next lines of the route start right away
        driveRunning = true;
        pros::Task([fwdVal, maxSpeedPercent, timeout]() {
            drivePID(fwdVal, maxSpeedPercent, timeout);
            driveRunning = false;
        });
    }
}

// ---------------- Turning ----------------

void turnToHeadingSmart(float theta, int timeout, TurnToHeadingParams params, bool async)
{
    // How far we have to turn, the short way around (-180 to 180)
    float angleDiff = theta - chassis.getPose().theta;
    while (angleDiff > 180) angleDiff -= 360;
    while (angleDiff < -180) angleDiff += 360;

    // Small turns need a minimum speed to get past friction,
    // only applied if the caller didn't set one
    if (params.minSpeed == 0)
    {
        float absAngleDiff = fabs(angleDiff);

        if (absAngleDiff < 15.0)
        {
            params.minSpeed = 40;
            params.earlyExitRange = 2;
        }
        else if (absAngleDiff < 30.0)
        {
            params.minSpeed = 30;
            params.earlyExitRange = 3;
        }
    }

    chassis.turnToHeading(theta, timeout, params, async);
}

// ---------------- Override helpers ----------------

// Clamp is open when HIGH and closed when LOW
// TUNE: how long the piston needs to fully open or close
const int CLAMP_DELAY = 150;

void grabPin()
{
    clamp.set_value(LOW);
    pros::delay(CLAMP_DELAY);
}

void releasePin()
{
    clamp.set_value(HIGH);
    pros::delay(CLAMP_DELAY);
}

// How many times the back roller has to bump the Toggle to reach each color
// TUNE: depends on which color the Toggle starts on and which way the roller turns it
const int TOGGLE_PRESSES_RED = 1;
const int TOGGLE_PRESSES_BLUE = 1;

// Back the roller into the Toggle to set it to our Alliance color,
// then pull away since a Toggle only counts when no Robot is touching it
void setToggle(double backupDist)
{
    int presses = red ? TOGGLE_PRESSES_RED : TOGGLE_PRESSES_BLUE;
    for (int p = 0; p < presses; p++) {
        drivePID(-backupDist, 40, 1000);
        pros::delay(150);
        drivePID(backupDist, 100, 1000);
    }
}

// Raise the lift to a preset, drive the Pin over the Goal, drop it,
// back away, then lower the lift
void placePin(int preset, double approachDist)
{
    liftToPreset(preset, true, 1500, 127); // the lift task holds it at this height
    drivePID(approachDist, 60, 1500);
    releasePin();
    drivePID(-approachDist, 100, 1500);
    // Lower in the background so the robot can head to the next target right away
    liftToPreset(0, false, 1500, 127);
}

// Fires the toggle holder piston, call again to pull it back
void triggerToggleHolder()
{
    toggleHolder.set_value(!toggleHolder.get_value());
}

// ---------------- Motorized toggles (auton) ----------------
// TUNE: how long the toggle motors spin each time toggle() is called
const int TOGGLE_TIME = 250;    // ms
// TUNE: out of 127, make it negative to spin the other way
const int TOGGLE_SPEED = 100;

// Spins both toggle motors for TOGGLE_TIME, then stops them
void toggle()
{
    toggleMotor.move(TOGGLE_SPEED);
    pros::delay(TOGGLE_TIME);
    toggleMotor.brake();
}

// ---------------- Toggle color sensor ----------------
// colorSens (devices.cpp) sits over the toggles and reads which color is showing.
// Run printToggleColor() (it's on brain line 2) and hold each color under the sensor to get your numbers.

// TUNE: red hue range, red counts when hue is between MIN and MAX.
// If red reads on both sides of 0 (like 350 and 5), set MIN bigger than MAX (MIN = 340, MAX = 20)
// and it will count 340-360 and 0-20
const double TOGGLE_RED_HUE_MIN = 10;
const double TOGGLE_RED_HUE_MAX = 20;
// TUNE: blue hue range
const double TOGGLE_BLUE_HUE_MIN = 180;
const double TOGGLE_BLUE_HUE_MAX = 210;
// TUNE: 0 to 1. Below this the color is too gray to trust (field tiles, metal, nothing there)
const double TOGGLE_MIN_SATURATION = 0.3;
// TUNE: ms per sensor reading. Default is 100 ms, which is way too slow for a sub-200 ms toggle.
// Lower = faster but noisier, the minimum is 3
const double TOGGLE_SENSOR_INTEGRATION_MS = 10;
// How often the loop checks the sensor, in ms. Faster than the sensor updates so no reading is missed
const int TOGGLE_POLL_MS = 5;

// Call once in initialize(): LED all the way on so field lighting doesn't change the readings,
// and the fast update rate
void initToggleSensor()
{
    colorSens.set_led_pwm(100);
    colorSens.set_integration_time(TOGGLE_SENSOR_INTEGRATION_MS);
}

ToggleColor getToggleColor()
{
    double hue = colorSens.get_hue();
    double sat = colorSens.get_saturation();

    // Unplugged or wrong port gives PROS_ERR_F (infinity), never trust that
    if (!std::isfinite(hue) || !std::isfinite(sat)) return ToggleColor::UNKNOWN;
    if (sat < TOGGLE_MIN_SATURATION) return ToggleColor::UNKNOWN;

    bool isRed = (TOGGLE_RED_HUE_MIN <= TOGGLE_RED_HUE_MAX)
                     ? (hue >= TOGGLE_RED_HUE_MIN && hue <= TOGGLE_RED_HUE_MAX)   // normal range
                     : (hue >= TOGGLE_RED_HUE_MIN || hue <= TOGGLE_RED_HUE_MAX);  // wraps past 0
    if (isRed) return ToggleColor::RED;
    if (hue >= TOGGLE_BLUE_HUE_MIN && hue <= TOGGLE_BLUE_HUE_MAX) return ToggleColor::BLUE;
    return ToggleColor::UNKNOWN;
}

bool toggleToColor(bool wantRed, int timeout)
{
    ToggleColor target = wantRed ? ToggleColor::RED : ToggleColor::BLUE;

    // If the sensor isn't answering, fall back to the old timed flip instead of spinning blind
    if (!std::isfinite(colorSens.get_hue())) {
        toggle();
        return false;
    }

    // Already our color, don't touch it
    if (getToggleColor() == target) return true;

    // BRAKE shorts the motor windings so it stops as fast as possible the instant we see the color
    toggleMotor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    toggleMotor.move(TOGGLE_SPEED);

    uint32_t start = pros::millis();
    bool reached = false;
    while (pros::millis() - start < (uint32_t)timeout) {
        if (getToggleColor() == target) {
            reached = true;
            break;
        }
        pros::delay(TOGGLE_POLL_MS);
    }

    toggleMotor.brake();
    return reached;
}

bool toggleToAlliance(int timeout)
{
    return toggleToColor(red, timeout);
}

void printToggleColor(int line)
{
    ToggleColor c = getToggleColor();
    const char* name = (c == ToggleColor::RED) ? "RED" : (c == ToggleColor::BLUE) ? "BLUE" : "???";
    pros::lcd::print(line, "Toggle %s  hue %.0f  sat %.2f", name,
                     colorSens.get_hue(), colorSens.get_saturation());
}

// Stops the drive as soon as the claw sensor sees a Pin
// pinDist: what the claw sensor reads (mm) with a Pin in the claw
void stopAtPin(int pinDist)
{
    while (chassis.isInMotion()) {
        if (clawDistance.get() < pinDist) {
            chassis.cancelMotion();
            return;
        }
        pros::delay(10);
    }
}

// Closes the clamp, then raises the lift a little so the Pin and Cup clear the floor
void grab()
{
    clamp.set_value(HIGH);
    delay(50);
    liftToPosition(80, 300, 127);
    pros::delay(150);
}

// True while a grabPin is watching for a Pin in the background
std::atomic<bool> grabRunning(false);

// Watches the claw sensor in the background, when it sees a Pin it stops the
// current LemLib move and grabs. The route keeps running while it waits
// pinDist: what the claw sensor reads (mm) with a Pin in the claw, timeout: ms to keep looking
void grabPin(int pinDist, int timeout)
{
    grabRunning = true;
    pros::Task([=] {
        uint32_t start = pros::millis();
        while (pros::millis() - start < (uint32_t)timeout) {
            if (clawDistance.get() < pinDist) {
                chassis.cancelMotion();  // stop driving so we don't push the Pin away
                grab();
                break;
            }
            pros::delay(10);
        }
        grabRunning = false;
    });
}

// Pauses until a grabPin running in the background has grabbed or given up
void waitForGrab()
{
    while (grabRunning) {
        pros::delay(10);
    }
}

// Inches from the middle of the robot to the middle of the claw
// TODO: measure this on the robot
const float CLAW_DIST = 7.0;

// Resets x and y off whatever the claw is sitting on (a Goal or the loader), keeps the heading
// Works at any angle, not just straight on
// x, y: the middle of the Goal (or loader Pin) on the field
void resetOnGoal(float x, float y)
{
    float theta = chassis.getPose().theta;
    float rad = theta * M_PI / 180.0;
    chassis.setPose(x - CLAW_DIST * sin(rad), y - CLAW_DIST * cos(rad), theta);
}
