#ifndef AUTON_SELECTOR_H
#define AUTON_SELECTOR_H

#include <string>
#include <vector>
#include <functional>

// A route name, the function that runs it, and the int passed to it
// Defined in auton_selector.cpp
struct AutonRoutine;

// Holds a list of routes and which one is picked
// Selections are numbered from 1, not 0
class AutonSelector
{
private:
    std::string listName; // shown on the brain so you know which list you're in
    std::vector<AutonRoutine> routines;
    int currentSelection;

public:
    // Copies the routes in, and the extra ones too if combineTesting is true
    // defaultSelection = the route it starts on, numbered from 1
    AutonSelector(const std::string &name, const AutonRoutine *routinesArray, size_t routineCount,
                  int defaultSelection = 1,
                  bool combineTesting = false,
                  const AutonRoutine *extraRoutinesArray = nullptr, size_t extraCount = 0);

    // Show the list name and selected route on the brain screen
    void displaySelectionBrain();

    // Step through the list, wrapping around at either end
    void prevSelection();
    void nextSelection();

    // Run the selected route
    void runSelection();

    int getRoutineCount() const;
};

// One selector per competition, each remembers its own selected route
extern AutonSelector vexSelector;
extern AutonSelector recfSelector;

// The list the brain buttons control and autonomous() runs
// The brain's left/right buttons step through its routes, center switches lists
extern AutonSelector *activeSelector;

// Flip activeSelector between the VEX and RECF lists
void switchAutonList();

// Alliance color, true = red
extern bool red;

#endif // AUTON_SELECTOR_H
