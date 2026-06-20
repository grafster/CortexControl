/*
 * OnScreenLog.h
 *
 * A minimal, dependency-free ring buffer for capturing diagnostic log lines
 * so they can be displayed on the touchscreen instead of (or as well as)
 * Serial — useful when the board is in a case with no UART access.
 *
 * Used by the patched USBConnection.cpp (drop this file into the SAME
 * sketch folder — Arduino will pick it up automatically) and read from
 * the main .ino's loop() to display on screen.
 *
 * Usage from anywhere (including inside library .cpp files, since this
 * header has no dependency on the sketch itself):
 *   #include "OnScreenLog.h"
 *   onScreenLog("Some message %d", value);
 *
 * Usage from the sketch to read lines for display:
 *   for (int i = 0; i < onScreenLogCount(); i++) {
 *     const char* line = onScreenLogGet(i);
 *     ...
 *   }
 */

#pragma once
#include <Arduino.h>
#include <stdarg.h>

#define ONSCREEN_LOG_MAX_LINES   12
#define ONSCREEN_LOG_LINE_LEN    100

// Internal storage — defined once via the ONSCREEN_LOG_IMPLEMENTATION guard
// in exactly one .cpp file (we do this in the main .ino), declared extern
// everywhere else so multiple files can share the same buffer.
extern char     g_onScreenLogLines[ONSCREEN_LOG_MAX_LINES][ONSCREEN_LOG_LINE_LEN];
extern int      g_onScreenLogCount;
extern int      g_onScreenLogHead;
extern portMUX_TYPE g_onScreenLogMux;

// Add a new log line (printf-style). Thread-safe — callable from any core
// or task, since the USB host runs on its own FreeRTOS task on core 0.
inline int onScreenLog(const char* fmt, va_list args) {
    char buf[ONSCREEN_LOG_LINE_LEN];
    
    int retVal = vsnprintf(buf, sizeof(buf), fmt, args);

    portENTER_CRITICAL(&g_onScreenLogMux);
    strncpy(g_onScreenLogLines[g_onScreenLogHead], buf, ONSCREEN_LOG_LINE_LEN - 1);
    g_onScreenLogLines[g_onScreenLogHead][ONSCREEN_LOG_LINE_LEN - 1] = '\0';
    g_onScreenLogHead = (g_onScreenLogHead + 1) % ONSCREEN_LOG_MAX_LINES;
    if (g_onScreenLogCount < ONSCREEN_LOG_MAX_LINES) g_onScreenLogCount++;
    portEXIT_CRITICAL(&g_onScreenLogMux);

    // Also send to Serial in case it IS available — costs nothing if not.
    Serial.println(buf);
    return retVal;
}

// Read back the Nth most recent line (0 = oldest currently stored).
// Returns "" if index is out of range.
inline const char* onScreenLogGet(int index) {
    if (index < 0 || index >= g_onScreenLogCount) return "";
    int oldestSlot = (g_onScreenLogHead - g_onScreenLogCount + ONSCREEN_LOG_MAX_LINES) % ONSCREEN_LOG_MAX_LINES;
    int slot = (oldestSlot + index) % ONSCREEN_LOG_MAX_LINES;
    return g_onScreenLogLines[slot];
}

inline int onScreenLogCount() {
    return g_onScreenLogCount;
}
