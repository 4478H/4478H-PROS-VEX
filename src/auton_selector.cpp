#include "auton_selector.h"
#include "auton_routes.h"
#include "recf_autons.h"
#include "devices.h"

struct AutonRoutine {
    std::string displayName;
    std::function<void(int)> func;
    int parameter = 1; // passed to func, the side for Override routes
};

// Alliance color, true = red
bool red = false;

AutonSelector::AutonSelector(const std::string& name, const AutonRoutine* routinesArray, size_t routineCount,
                             int defaultSelection,
                             bool combineTesting,
                             const AutonRoutine* extraRoutinesArray, size_t extraCount)
    : listName(name) {
    for (size_t i = 0; i < routineCount; i++) {
        if (routinesArray[i].func == nullptr) {
            pros::lcd::clear_line(3);
            pros::lcd::print(3, "Routine %d has null function", i);
        }
        routines.push_back(routinesArray[i]);
    }

    if (combineTesting && extraRoutinesArray != nullptr) {
        for (size_t i = 0; i < extraCount; i++) {
            if (extraRoutinesArray[i].func == nullptr) {
                pros::lcd::clear_line(3);
                pros::lcd::print(3, "Extra routine %d has null function", i);
            }
            routines.push_back(extraRoutinesArray[i]);
        }
    }

    // Route the robot starts on, numbered from 1 (4 = the 4th route in the list)
    // Falls back to the first route if the number is off the end of the list
    currentSelection = (defaultSelection >= 1 && defaultSelection <= (int)routines.size()) ? defaultSelection : 1;
}

void AutonSelector::displaySelectionBrain() {
    if (currentSelection < 1 || currentSelection > routines.size()) {
        pros::lcd::clear_line(7);
        pros::lcd::print(7, "Invalid selection: %i", currentSelection);
        return;
    }
    pros::lcd::clear_line(7);
    pros::lcd::print(7, "%s Autons  %d/%d  (center = switch list)", listName.c_str(),
                     currentSelection, (int)routines.size());
    pros::lcd::clear_line(6);
    pros::lcd::print(6, "%s", routines[currentSelection - 1].displayName.c_str());
}

void AutonSelector::prevSelection() {
    currentSelection = (currentSelection - 2 + routines.size()) % routines.size() + 1;
}

void AutonSelector::nextSelection() {
    currentSelection = currentSelection % routines.size() + 1;
}

void AutonSelector::runSelection() {
    if (currentSelection < 1 || currentSelection > routines.size()) {
        pros::lcd::clear_line(7);
        pros::lcd::print(7, "Invalid selection: %d", currentSelection);
        return;
    }

    const AutonRoutine& selectedRoutine = routines[currentSelection - 1];
    if (selectedRoutine.func) {
        selectedRoutine.func(selectedRoutine.parameter);
    }
}

int AutonSelector::getRoutineCount() const {
    return routines.size();
}

// Routes that show up in each list, in order
// Format: {name shown on the brain, route function, parameter}
// Each list needs at least one route in it

// ---------------- VEX routes ----------------
const AutonRoutine VEX_ROUTINES[] = {
    // Override routes: 1 = start on your Alliance Station wall (Q1), -1 = start on the side wall (Q2)
    // Red and blue use the same routes
    {"Red Loader Side", redLoaderSideOneGoal, 1},
    {"Loader Side 2 Goal", loaderSide2Goal, 1},
    // only one robot per Alliance can run AWP Stack, see auton_routes.cpp
    {"Q1 AWP Stack", awpStack, 1},
    {"Q2 AWP Stack", awpStack, -1},
    {"left side", leftSideOneGoal, 1},
    {"Close 4 Pin", close4Pin, 1},
    {"Far 4 Pin", far4Pin, 1},
    {"3 Cup 1 Goal", threecup1goal, 1},
    {"VEX Skills", vexSkills, 1},
};

// ---------------- RECF routes ----------------
const AutonRoutine RECF_ROUTINES[] = {
    {"PID Testing", PIDTesting, 1},
    {"Wall Test", wallTest, 1},
    {"left 3 pin", left3Pin, 1},
    {"right 3 pin", right3Pin, 1},
    {"left 3 pin mid rush", left3PinMidRush, 1},
    {"Skills", skills, 1},
    {"left alliance", leftAlliance, 1},
    {"left alliance 2 (curves)", leftAlliance2, 1},
    {"right alliance", rightAlliance, 1},
    {"right alliance 2 (curves)", rightAlliance2, 1},
};

// Last number = the route each list starts on, numbered from 1
// If you reorder a list, update its number
AutonSelector vexSelector("VEX", VEX_ROUTINES, sizeof(VEX_ROUTINES) / sizeof(VEX_ROUTINES[0]), 7);
AutonSelector recfSelector("RECF", RECF_ROUTINES, sizeof(RECF_ROUTINES) / sizeof(RECF_ROUTINES[0]), 7); // 7 = left alliance

// The list the robot boots into
AutonSelector* activeSelector = &recfSelector;

void switchAutonList() {
    activeSelector = (activeSelector == &vexSelector) ? &recfSelector : &vexSelector;
}
