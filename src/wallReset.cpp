#include "wallReset.h"
#include "devices.h"
#include <cmath>

// ============================================================================
//  FILL THESE IN
// ============================================================================

// Measure from the TRACKING CENTER (middle of the drivetrain, between the left and right
// wheels, halfway front-to-back) to the FACE of each sensor.
//   right:   sideways distance, NEGATIVE for the left sensor, POSITIVE for the right one
//   forward: + if the sensor is in front of center, - if behind
const DistMount RIGHT_SENSOR { &rightDistance,  4.3, 1.5,  90 };   // TODO: measure

// Distance from the field center to the INSIDE face of each wall. A real field is about
// 140.4" inside, so 70.2. Your start pose (x = 62.568 with the robot's back on the wall)
// agrees with that. Check it with distanceDebug() at a known spot.
static const double WALL = 70.2;

// Ignore readings farther than this. The sensor is about +/-0.6" up close but gets worse
// (about 5% of the distance) far away, so long readings aren't worth trusting.
static const double MAX_RANGE_IN = 40.0;

// ============================================================================

static double degToRad(double d) { return d * M_PI / 180.0; }

// Average a few readings and return inches, or -1 if the sensor isn't seeing anything solid.
static double readInches(pros::Distance& s, int samples = 5) {
    double sum = 0;
    int good = 0;
    for (int k = 0; k < samples; k++) {
        int mm = s.get();                          // 9999 = nothing in range
        if (mm > 0 && mm < 2000) { sum += mm; good++; }
        pros::delay(10);
    }
    if (good < samples - 1) return -1;
    return (sum / good) / 25.4;
}

// Works out the new x or y. Returns false if the beam isn't pointing at a wall.
static bool solve(const DistMount& m, const lemlib::Pose& p, double d, char& axis, double& value) {
    double th = degToRad(p.theta);
    // Where the sensor is on the field. In LemLib heading 0 = +y and 90 = +x,
    // forward = (sin th, cos th) and right = (cos th, -sin th).
    double offX = m.right * std::cos(th) + m.forward * std::sin(th);
    double offY = -m.right * std::sin(th) + m.forward * std::cos(th);

    double beamDeg = std::fmod(p.theta + m.beam + 720.0, 360.0);
    double bx = std::sin(degToRad(beamDeg));
    double by = std::cos(degToRad(beamDeg));

    // Only trust the beam when it's within 15 degrees of square to a wall
    auto near = [&](double target) {
        double diff = std::fabs(std::fmod(beamDeg - target + 540.0, 360.0) - 180.0);
        return diff <= 15.0;
    };

    if (near(90))  { axis = 'x'; value =  WALL - d * bx - offX; return true; }   // +x wall
    if (near(270)) { axis = 'x'; value = -WALL - d * bx - offX; return true; }   // -x wall
    if (near(0))   { axis = 'y'; value =  WALL - d * by - offY; return true; }   // +y wall
    if (near(180)) { axis = 'y'; value = -WALL - d * by - offY; return true; }   // -y wall
    return false;
}

bool resetFromWall(const DistMount& m, double maxCorrection) {
    double d = readInches(*m.sensor);
    if (d < 0 || d > MAX_RANGE_IN) return false;

    lemlib::Pose p = chassis.getPose();
    char axis;
    double value;
    if (!solve(m, p, d, axis, value)) return false;

    double old = (axis == 'x') ? p.x : p.y;
    if (std::fabs(value - old) > maxCorrection) return false;   // probably hit a pin/cup, not the wall

    if (axis == 'x') chassis.setPose(value, p.y, p.theta);
    else             chassis.setPose(p.x, value, p.theta);
    return true;
}

void distanceDebug() {
    lemlib::Pose p = chassis.getPose();
    double dr = readInches(rightDistance);
    char ax;
    double v;
    pros::lcd::print(0, "Claw %d mm", clawDistance.get());
    if (dr > 0 && solve(RIGHT_SENSOR, p, dr, ax, v)) pros::lcd::print(1, "R %.1fin -> %c = %.1f", dr, ax, v);
    else                                             pros::lcd::print(1, "R %.1fin -> no wall", dr);
    pros::lcd::print(2, "Odom x %.1f y %.1f th %.1f", p.x, p.y, p.theta);
}
