// GpsArrows on VISE: the few ViceHook-style calls GpsArrows uses, implemented inside the plugin
// (src/vise_host.cpp) on top of the VISE C ABI. Nothing is imported from ViceHook.dll.
//
// natives.h / nativecaller.h / types.h next to this file come from ViceHook's SDK (MIT, see LICENSE-ViceHook;
// the native list is CC BY 4.0, see LICENSE-nativedb). They only need nativeInit / nativePush64 / nativeCall.
#pragma once
#include <windows.h>
#include <cstdint>
#include "types.h"

// ---- script fiber (VISE register_script / script_wait)
void scriptWait(DWORD ms);
#define WAIT(ms) scriptWait(ms)

// ---- natives (VISE invoke_native). Script fiber only. nativeCall returns 16 result cells (VISE fills up to 4).
void nativeInit(uint64_t id);
void nativePush64(uint64_t cell);
uint64_t* nativeCall();
// Natives called since the last call (count, total ms, the `top` slowest by total time), then starts again.
#include <string>
std::string nativeStats(int top);

// ---- misc
void logLine(const char* utf8);              // to vise.log
void showNotification(const char* utf8);     // the game's own hint box (VISE::_SHOW_HINT). Script fiber only
// Debug status line on VISE's overlay (only drawn while Debug=1). Any thread.
void setDebugText(const char* utf8);

// The game image's base address (0 when unknown) and a fault-safe read of game memory.
uint64_t gameImageBase();
bool readGameMemory(uint64_t address, void* out, size_t n);
// The same without checking the pages first (VirtualQuery is slow under the runner): only an access violation is
// caught. For the game's own data structures, read often.
bool readGameMemoryFast(uint64_t address, void* out, size_t n);
// ---- spawning. Creates a prop the way the game's own scripts do (CREATE_OBJECT_NO_OFFSET with the calling script
// program's object task token) and waits for it (a few frames): script fiber only. FALSE when it failed (vise.log
// says why). Build 1.0.2.1 only.
BOOL spawnObject(uint64_t modelKey, Vector3 pos, Object* out);
