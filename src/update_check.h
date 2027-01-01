// GpsArrows: is a newer release out? Asks GitHub for the latest release of GPS HUD, on a thread of its own, at most
// once a day (the answer is kept in a small state file and used again until then).
#pragma once
#include <string>

// Starts the check (once per load; later calls do nothing). `current` is this build's version ("1.6.0"); a build
// without a version number ("dev") does not ask.
void updateCheckStart(const std::string& stateFile, const char* current);

// Once the check is done, returns true once, with a line for vise.log and the newer release's tag ("v1.7.0", empty
// when there is none). Never blocks.
bool updateCheckTake(std::string* logLine, std::string* newer);

// The on-screen notice is shown once per new release: whether `tag` was announced already, and mark it as announced.
bool updateAnnounced(const std::string& tag);
void updateMarkAnnounced(const std::string& tag);

// The plugin is unloading. The thread keeps the module loaded until it is done, so nothing has to wait for it.
void updateCheckStop();

// Compares two version strings ("1.6.0", "v1.7"): negative, zero or positive. Returns false if either is not one.
bool compareVersions(const char* a, const char* b, int* result);
