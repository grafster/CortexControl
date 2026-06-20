/*
 * Nano Cortex MIDI Controller
 * Waveshare ESP32-S3 Touch LCD 4.3B
 * Using ESP32_Host_MIDI by Saulo Verissimo
 *
 * Built on the exact same foundation as Waveshare's working 09_lvgl_Porting
 * example: esp_display_panel.hpp + Board class + lvgl_port_init/lock/unlock.
 *
 * ── REQUIRED: copy these 2 files from the 09_lvgl_Porting example folder ─────
 * into THIS sketch's folder (same place as this .ino file):
 *   - lvgl_port.h
 *   - lvgl_port.cpp
 * These are the files that make lvgl_port_init() / lvgl_port_lock() etc. work.
 * They are NOT a separate library — they're per-sketch files Waveshare ships
 * alongside each LVGL example.
 *
 * ── Arduino IDE Tools (confirmed working settings) ────────────────────────────
 *   Board:            ESP32S3 Dev Module
 *   PSRAM:            OPI PSRAM        ← MUST be enabled, this was the fix
 *   Flash Size:       16MB
 *   USB CDC on Boot:  Disabled
 *   USB Mode:         USB Host
 *
 * ── Libraries (the ones bundled in the Waveshare demo ZIP, already working) ──
 *   • ESP32_Display_Panel  (esp_display_panel.hpp)
 *   • ESP32_IO_Expander
 *   • lvgl v8.4.0
 *   • ESP32_Host_MIDI  by sauloverissimo   (install from Library Manager)
 *
 * ── lv_conf.h: one more font needed for the idle screen fallback ─────────────
 *   Open lv_conf.h and make sure this is enabled (change 0 to 1 if needed):
 *     #define LV_FONT_MONTSERRAT_48  1
 *   (Used only as a fallback for long preset names — see lv_font_liberation_180.c)
 *
 * ── Required extra file in this sketch folder ─────────────────────────────────
 *   lv_font_liberation_180.c  — a custom 180px bold font generated specifically
 *   for the big "now playing" idle screen, since LVGL's built-in fonts only go
 *   up to 48px. Generated from Liberation Sans Bold, ASCII range only (space
 *   through tilde — covers all letters/numbers/basic punctuation, no accents).
 *   Just needs to sit alongside this .ino — Arduino compiles it automatically
 *   as part of the sketch, no library install needed.
 *
 * ── Hardware ─────────────────────────────────────────────────────────────────
 *   A regular USB-C to USB-C cable works fine — no USB-C OTG adapter/cable
 *   needed. Plug it straight from the board's native USB-C port into the
 *   Nano Cortex's USB-C port. (USB_SEL on the IO expander still has to be
 *   driven LOW in setup() to route the shared pins to USB instead of CAN —
 *   that part hasn't changed, only the cable.)
 *   Upload via the board's UART USB port.
 */

#include <Arduino.h>
#include <esp_display_panel.hpp>
#include <lvgl.h>
#include "lvgl_port.h"

#include <ESP32_Host_MIDI.h>
#include <USBConnection.h>
#include "OnScreenLog.h"  // shared log ring buffer — must be in this sketch folder
#include "esp_log.h"
#include <stdarg.h>
#include <Preferences.h>  // built into ESP32 Arduino core — NVS flash key/value storage

// ─── Storage for the OnScreenLog ring buffer ──────────────────────────────────
// OnScreenLog.h declares these as extern; exactly one .cpp/.ino must define
// them. This is that one place.
char         g_onScreenLogLines[ONSCREEN_LOG_MAX_LINES][ONSCREEN_LOG_LINE_LEN];
int          g_onScreenLogCount = 0;
int          g_onScreenLogHead  = 0;
portMUX_TYPE g_onScreenLogMux   = portMUX_INITIALIZER_UNLOCKED;

using namespace esp_panel::drivers;
using namespace esp_panel::board;

// Large 90px bold font for the idle "now playing" screen, generated from
// Liberation Sans Bold. Must have lv_font_liberation_180.c in this same
// sketch folder (compiles in directly, no extra library needed).
extern "C" const lv_font_t lv_font_liberation_180;

// ─── MIDI channel ─────────────────────────────────────────────────────────────
// Nano Cortex defaults to channel 1. Match the Cortex Cloud app setting.
#define MIDI_CHANNEL 1

// ─── Preset name lookup table (PC 0–63 → name) ───────────────────────────────
// DEFAULT_PRESET_NAMES is the factory fallback, used the first time the
// board boots (or for any slot that's never been renamed). The names that
// are actually shown/edited live in presetNames[][] below, loaded from NVS
// flash at boot and overwritten there whenever you rename a preset.
const char* DEFAULT_PRESET_NAMES[64] = {
  /* 00 */ "Clean Tone",
  /* 01 */ "Crunch",
  /* 02 */ "Lead OD",
  /* 03 */ "High Gain",
  /* 04 */ "Fuzz",
  /* 05 */ "Blues Drive",
  /* 06 */ "Ambient Clean",
  /* 07 */ "Big Reverb",
  /* 08 */ "Slap Delay",
  /* 09 */ "Chorus Clean",
  /* 10 */ "Wah Lead",
  /* 11 */ "Octave Fuzz",
  /* 12 */ "Nashville Twang",
  /* 13 */ "Modern Metal",
  /* 14 */ "Shoegaze",
  /* 15 */ "Fingerpick",
  /* 16 */ "Empty", /* 17 */ "Empty", /* 18 */ "Empty", /* 19 */ "Empty",
  /* 20 */ "Empty", /* 21 */ "Empty", /* 22 */ "Empty", /* 23 */ "Empty",
  /* 24 */ "Empty", /* 25 */ "Empty", /* 26 */ "Empty", /* 27 */ "Empty",
  /* 28 */ "Empty", /* 29 */ "Empty", /* 30 */ "Empty", /* 31 */ "Empty",
  /* 32 */ "Empty", /* 33 */ "Empty", /* 34 */ "Empty", /* 35 */ "Empty",
  /* 36 */ "Empty", /* 37 */ "Empty", /* 38 */ "Empty", /* 39 */ "Empty",
  /* 40 */ "Empty", /* 41 */ "Empty", /* 42 */ "Empty", /* 43 */ "Empty",
  /* 44 */ "Empty", /* 45 */ "Empty", /* 46 */ "Empty", /* 47 */ "Empty",
  /* 48 */ "Empty", /* 49 */ "Empty", /* 50 */ "Empty", /* 51 */ "Empty",
  /* 52 */ "Empty", /* 53 */ "Empty", /* 54 */ "Empty", /* 55 */ "Empty",
  /* 56 */ "Empty", /* 57 */ "Empty", /* 58 */ "Empty", /* 59 */ "Empty",
  /* 60 */ "Empty", /* 61 */ "Empty", /* 62 */ "Empty", /* 63 */ "Empty",
};

// Editable preset names actually used by the UI. 31 chars + null terminator
// — generous for the on-screen buttons and the big idle-screen label.
#define PRESET_NAME_MAXLEN 32
char presetNames[64][PRESET_NAME_MAXLEN];

Preferences presetPrefs;  // NVS namespace "presets", keys "0".."63"

// Loads every preset name from flash, falling back to the factory default
// for any slot that's never been saved (e.g. first boot ever).
void loadPresetNames() {
  presetPrefs.begin("presets", true);  // read-only
  for (int i = 0; i < 64; i++) {
    char key[4];
    snprintf(key, sizeof(key), "%d", i);
    String stored = presetPrefs.getString(key, "");
    if (stored.length() > 0) {
      strncpy(presetNames[i], stored.c_str(), PRESET_NAME_MAXLEN - 1);
      presetNames[i][PRESET_NAME_MAXLEN - 1] = '\0';
    } else {
      strncpy(presetNames[i], DEFAULT_PRESET_NAMES[i], PRESET_NAME_MAXLEN - 1);
      presetNames[i][PRESET_NAME_MAXLEN - 1] = '\0';
    }
  }
  presetPrefs.end();
}

// Saves a single preset name to flash and updates the in-memory copy used
// by the UI. Only writes the one changed key — NVS wear is per-key, so this
// doesn't touch the other 63 slots.
void savePresetName(int pc, const char* name) {
  if (pc < 0 || pc > 63) return;
  strncpy(presetNames[pc], name, PRESET_NAME_MAXLEN - 1);
  presetNames[pc][PRESET_NAME_MAXLEN - 1] = '\0';

  char key[4];
  snprintf(key, sizeof(key), "%d", pc);
  presetPrefs.begin("presets", false);  // read/write
  presetPrefs.putString(key, presetNames[pc]);
  presetPrefs.end();
}

// ─── State ────────────────────────────────────────────────────────────────────
USBConnection usbHost;
bool usbInitOk = false;   // result of usbHost.begin() — shown permanently in debug box
bool usbSelOk  = false;   // whether we successfully set USB_SEL to enable USB mode
int  currentPreset = -1;
int  pageOffset    = 0;
int  lastEventIdx  = 0;

#define PRESETS_PER_PAGE 16
#define BUTTONS_PER_ROW   4

// ─── Idle "now playing" screen ────────────────────────────────────────────────
#define IDLE_TIMEOUT_MS   6000   // show idle screen after this long with no touch
uint32_t lastTouchMs   = 0;
bool     idleScreenShown = false;
static lv_obj_t* idle_screen;       // full-screen overlay
static lv_obj_t* idle_lbl_num;
static lv_obj_t* idle_lbl_name;

// ─── Colours ──────────────────────────────────────────────────────────────────
#define COL_BG        lv_color_hex(0x1A1A2E)
#define COL_PANEL     lv_color_hex(0x16213E)
#define COL_ACCENT    lv_color_hex(0xE94560)
#define COL_IDLE_BTN  lv_color_hex(0x0F3460)
#define COL_TEXT      lv_color_hex(0xEEEEEE)
#define COL_DIM       lv_color_hex(0x888888)
#define COL_OK        lv_color_hex(0x00FF88)

#define DISPLAY_W 800
#define DISPLAY_H 480

// ─── LVGL widget handles ──────────────────────────────────────────────────────
static lv_obj_t* lbl_preset_num;
static lv_obj_t* lbl_preset_name;
static lv_obj_t* lbl_status;
static lv_obj_t* btn_prev_page;
static lv_obj_t* btn_next_page;
static lv_obj_t* lbl_page;
static lv_obj_t* preset_buttons[PRESETS_PER_PAGE];
static lv_obj_t* preset_btn_labels[PRESETS_PER_PAGE];
static lv_obj_t* lbl_debug;   // on-screen debug readout — no UART needed
static lv_obj_t* lbl_usblog;  // scrollable USB enumeration log panel

// ─── Rename popup (long-press a preset button to rename it) ──────────────────
static lv_obj_t* rename_overlay;    // dims the screen behind the popup
static lv_obj_t* rename_panel;
static lv_obj_t* rename_textarea;
static lv_obj_t* rename_keyboard;
static lv_obj_t* rename_title;
int renameTargetPc = -1;            // which preset is being renamed, -1 = none

void updateIdleScreenContent();

// ─── UI helpers ───────────────────────────────────────────────────────────────
// Rewrites all 16 button labels/styles — only needed when changing PAGE
// (i.e. the set of 16 presets on screen has changed), not on every preset
// change within the same page. Use highlightActivePreset() for that instead.
void refreshButtonPage() {
  int totalPages  = (64 + PRESETS_PER_PAGE - 1) / PRESETS_PER_PAGE;
  int currentPage = pageOffset / PRESETS_PER_PAGE;

  char pageBuf[40];
  snprintf(pageBuf, sizeof(pageBuf), "Page %d / %d   (PC %d-%d)",
           currentPage + 1, totalPages,
           pageOffset, pageOffset + PRESETS_PER_PAGE - 1);
  lv_label_set_text(lbl_page, pageBuf);

  for (int i = 0; i < PRESETS_PER_PAGE; i++) {
    int pc = pageOffset + i;
    char buf[56];
    snprintf(buf, sizeof(buf), "#%d\n%s", pc, presetNames[pc]);
    lv_label_set_text(preset_btn_labels[i], buf);
    bool active = (pc == currentPreset);
    lv_obj_set_style_bg_color(preset_buttons[i],
                              active ? COL_ACCENT : COL_IDLE_BTN, 0);
    lv_obj_set_style_border_width(preset_buttons[i], active ? 2 : 0, 0);
    lv_obj_set_style_border_color(preset_buttons[i], COL_TEXT, 0);
  }
  if (pageOffset == 0) lv_obj_add_state(btn_prev_page, LV_STATE_DISABLED);
  else lv_obj_clear_state(btn_prev_page, LV_STATE_DISABLED);
  if (pageOffset + PRESETS_PER_PAGE >= 64) lv_obj_add_state(btn_next_page, LV_STATE_DISABLED);
  else lv_obj_clear_state(btn_next_page, LV_STATE_DISABLED);
}

// Lightweight update: only touches the previously-active and newly-active
// buttons on the CURRENT page. Call this instead of refreshButtonPage()
// when the preset changes but the page doesn't — avoids redrawing all 16
// buttons (and their labels) on every single preset change.
void highlightActivePreset(int previousPreset) {
  // Clear old highlight, if it was on the visible page
  if (previousPreset >= pageOffset && previousPreset < pageOffset + PRESETS_PER_PAGE) {
    int idx = previousPreset - pageOffset;
    lv_obj_set_style_bg_color(preset_buttons[idx], COL_IDLE_BTN, 0);
    lv_obj_set_style_border_width(preset_buttons[idx], 0, 0);
  }
  // Apply new highlight, if it's on the visible page
  if (currentPreset >= pageOffset && currentPreset < pageOffset + PRESETS_PER_PAGE) {
    int idx = currentPreset - pageOffset;
    lv_obj_set_style_bg_color(preset_buttons[idx], COL_ACCENT, 0);
    lv_obj_set_style_border_width(preset_buttons[idx], 2, 0);
    lv_obj_set_style_border_color(preset_buttons[idx], COL_TEXT, 0);
  }
}

void applyPreset(int pc) {
  if (pc < 0 || pc > 63) return;
  int previousPreset = currentPreset;
  currentPreset = pc;

  char numBuf[10];
  snprintf(numBuf, sizeof(numBuf), "PC %d", pc);
  lv_label_set_text(lbl_preset_num,  numBuf);
  lv_label_set_text(lbl_preset_name, presetNames[pc]);

  int correctPage = (pc / PRESETS_PER_PAGE) * PRESETS_PER_PAGE;
  if (correctPage != pageOffset) {
    // Page changed — full redraw needed since the visible button set changed
    pageOffset = correctPage;
    refreshButtonPage();
  } else {
    // Same page — just move the highlight, don't touch the other 14 buttons
    highlightActivePreset(previousPreset);
  }

  // Keep the idle screen's content in sync even while it's hidden, so it's
  // correct the instant it's shown. If it's already visible (e.g. a PC
  // arrived from the pedal while idle), update it live.
  if (idleScreenShown) {
    updateIdleScreenContent();
  }
}

// ─── Button callbacks ─────────────────────────────────────────────────────────
void presetButtonCb(lv_event_t* e) {
  int idx = (int)(intptr_t)lv_event_get_user_data(e);
  int pc  = pageOffset + idx;
  midiHandler.sendProgramChange(MIDI_CHANNEL, (uint8_t)pc);
  applyPreset(pc);

  // Debug: confirm the send actually happened, with what channel/value
  char sendBuf[100];
  snprintf(sendBuf, sizeof(sendBuf),
           "DEBUG\nSent PC:\nchannel=%d\nprogram=%d", MIDI_CHANNEL, pc);
  lv_label_set_text(lbl_debug, sendBuf);
}
void prevPageCb(lv_event_t* e) {
  if (pageOffset >= PRESETS_PER_PAGE) { pageOffset -= PRESETS_PER_PAGE; refreshButtonPage(); }
}
void nextPageCb(lv_event_t* e) {
  if (pageOffset + PRESETS_PER_PAGE < 64) { pageOffset += PRESETS_PER_PAGE; refreshButtonPage(); }
}

// Long-press a preset button to rename it. LVGL suppresses the normal
// CLICKED event once a long-press has fired, so this won't also send a
// program change.
void openRenamePopup(int pc);
void presetButtonLongPressCb(lv_event_t* e) {
  int idx = (int)(intptr_t)lv_event_get_user_data(e);
  int pc  = pageOffset + idx;
  openRenamePopup(pc);
}

// ─── Rename popup ───────────────────────────────────────────────────────────
void closeRenamePopup();  // forward declaration (used inside lambdas below)
void buildRenamePopup() {
  // Full-screen background, also closes the popup if tapped outside the panel.
  // IMPORTANT: this is fully opaque (LV_OPA_COVER), not semi-transparent.
  // A translucent overlay forces LVGL to recomposite its whole area against
  // the button grid underneath on every redraw — which is what was causing
  // the grid to flash through every time a keyboard key was pressed. Opaque
  // means LVGL only needs to redraw the small area that actually changed.
  rename_overlay = lv_obj_create(lv_scr_act());
  lv_obj_set_size(rename_overlay, DISPLAY_W, DISPLAY_H);
  lv_obj_set_pos(rename_overlay, 0, 0);
  lv_obj_set_style_bg_color(rename_overlay, COL_BG, 0);
  lv_obj_set_style_bg_opa(rename_overlay, LV_OPA_COVER, 0);
  lv_obj_set_style_border_width(rename_overlay, 0, 0);
  lv_obj_set_style_radius(rename_overlay, 0, 0);
  lv_obj_clear_flag(rename_overlay, LV_OBJ_FLAG_SCROLLABLE);

  rename_panel = lv_obj_create(rename_overlay);
  lv_obj_set_size(rename_panel, 440, 180);
  lv_obj_align(rename_panel, LV_ALIGN_TOP_MID, 0, 20);
  lv_obj_set_style_bg_color(rename_panel, COL_PANEL, 0);
  lv_obj_set_style_radius(rename_panel, 10, 0);
  lv_obj_set_style_border_width(rename_panel, 1, 0);
  lv_obj_set_style_border_color(rename_panel, COL_ACCENT, 0);
  lv_obj_clear_flag(rename_panel, LV_OBJ_FLAG_SCROLLABLE);

  rename_title = lv_label_create(rename_panel);
  lv_obj_set_style_text_color(rename_title, COL_TEXT, 0);
  lv_obj_set_style_text_font(rename_title, &lv_font_montserrat_16, 0);
  lv_obj_align(rename_title, LV_ALIGN_TOP_LEFT, 12, 10);

  rename_textarea = lv_textarea_create(rename_panel);
  lv_textarea_set_one_line(rename_textarea, true);
  lv_textarea_set_max_length(rename_textarea, PRESET_NAME_MAXLEN - 1);
  lv_obj_set_size(rename_textarea, 380, 44);
  lv_obj_align(rename_textarea, LV_ALIGN_TOP_LEFT, 12, 45);

  lv_obj_t* btn_save = lv_btn_create(rename_panel);
  lv_obj_set_size(btn_save, 80, 44);
  lv_obj_align(btn_save, LV_ALIGN_BOTTOM_RIGHT, -100, 0);
  lv_obj_set_style_bg_color(btn_save, COL_OK, 0);
  lv_obj_t* lbl_save = lv_label_create(btn_save);
  lv_label_set_text(lbl_save, "Save");
  lv_obj_set_style_text_color(lbl_save, lv_color_hex(0x000000), 0);
  lv_obj_center(lbl_save);
  lv_obj_add_event_cb(btn_save, [](lv_event_t* e) {
    if (renameTargetPc >= 0) {
      const char* newName = lv_textarea_get_text(rename_textarea);
      if (strlen(newName) == 0) newName = "Empty";
      savePresetName(renameTargetPc, newName);
      refreshButtonPage();
      if (renameTargetPc == currentPreset) {
        lv_label_set_text(lbl_preset_name, presetNames[currentPreset]);
        if (idleScreenShown) updateIdleScreenContent();
      }
    }
    closeRenamePopup();
  }, LV_EVENT_CLICKED, NULL);

  lv_obj_t* btn_cancel = lv_btn_create(rename_panel);
  lv_obj_set_size(btn_cancel, 80, 44);
  lv_obj_align(btn_cancel, LV_ALIGN_BOTTOM_RIGHT, -12, 0);
  lv_obj_set_style_bg_color(btn_cancel, COL_DIM, 0);
  lv_obj_t* lbl_cancel = lv_label_create(btn_cancel);
  lv_label_set_text(lbl_cancel, "Cancel");
  lv_obj_center(lbl_cancel);
  lv_obj_add_event_cb(btn_cancel, [](lv_event_t* e) { closeRenamePopup(); }, LV_EVENT_CLICKED, NULL);

  rename_keyboard = lv_keyboard_create(rename_overlay);
  lv_obj_set_size(rename_keyboard, DISPLAY_W, 230);
  lv_obj_align(rename_keyboard, LV_ALIGN_BOTTOM_MID, 0, 0);
  lv_keyboard_set_textarea(rename_keyboard, rename_textarea);
  lv_obj_add_event_cb(rename_keyboard, [](lv_event_t* e) {
    lv_event_code_t code = lv_event_get_code(e);
    lastTouchMs = millis();  // typing counts as activity — keep the idle timer from firing
    if (code == LV_EVENT_READY) {
      // Enter/checkmark on the keyboard = same as tapping Save
      if (renameTargetPc >= 0) {
        const char* newName = lv_textarea_get_text(rename_textarea);
        if (strlen(newName) == 0) newName = "Empty";
        savePresetName(renameTargetPc, newName);
        refreshButtonPage();
        if (renameTargetPc == currentPreset) {
          lv_label_set_text(lbl_preset_name, presetNames[currentPreset]);
          if (idleScreenShown) updateIdleScreenContent();
        }
      }
      closeRenamePopup();
    } else if (code == LV_EVENT_CANCEL) {
      closeRenamePopup();
    }
  }, LV_EVENT_ALL, NULL);

  lv_obj_add_flag(rename_overlay, LV_OBJ_FLAG_HIDDEN);
}

void openRenamePopup(int pc) {
  if (pc < 0 || pc > 63) return;
  renameTargetPc = pc;
  char titleBuf[40];
  snprintf(titleBuf, sizeof(titleBuf), "Rename Preset #%d", pc);
  lv_label_set_text(rename_title, titleBuf);
  lv_textarea_set_text(rename_textarea, presetNames[pc]);
  lv_obj_clear_flag(rename_overlay, LV_OBJ_FLAG_HIDDEN);
  lv_obj_move_foreground(rename_overlay);
  lastTouchMs = millis();
}

void closeRenamePopup() {
  renameTargetPc = -1;
  lv_obj_add_flag(rename_overlay, LV_OBJ_FLAG_HIDDEN);
}

// ─── Build UI ─────────────────────────────────────────────────────────────────
void buildUI() {
  lv_obj_t* scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, COL_BG, 0);
  lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

  // Top bar
  lv_obj_t* top = lv_obj_create(scr);
  lv_obj_set_size(top, DISPLAY_W, 100);
  lv_obj_set_pos(top, 0, 0);
  lv_obj_set_style_bg_color(top, COL_PANEL, 0);
  lv_obj_set_style_border_width(top, 0, 0);
  lv_obj_set_style_radius(top, 0, 0);
  lv_obj_clear_flag(top, LV_OBJ_FLAG_SCROLLABLE);

  lbl_preset_num = lv_label_create(top);
  lv_label_set_text(lbl_preset_num, "-");
  lv_obj_set_style_text_color(lbl_preset_num, COL_ACCENT, 0);
  lv_obj_set_style_text_font(lbl_preset_num, &lv_font_montserrat_30, 0);
  lv_obj_align(lbl_preset_num, LV_ALIGN_LEFT_MID, 20, 0);

  lbl_preset_name = lv_label_create(top);
  lv_label_set_text(lbl_preset_name, "Connect Nano Cortex via USB");
  lv_obj_set_style_text_color(lbl_preset_name, COL_TEXT, 0);
  lv_obj_set_style_text_font(lbl_preset_name, &lv_font_montserrat_30, 0);
  lv_obj_align(lbl_preset_name, LV_ALIGN_CENTER, 30, 0);

  lbl_status = lv_label_create(top);
  lv_label_set_text(lbl_status, LV_SYMBOL_CLOSE " No MIDI");
  lv_obj_set_style_text_color(lbl_status, COL_ACCENT, 0);
  lv_obj_set_style_text_font(lbl_status, &lv_font_montserrat_16, 0);
  lv_obj_align(lbl_status, LV_ALIGN_RIGHT_MID, -60, 0);

  // Single toggle button for both debug overlays (debug box + USB log).
  // Both start hidden — tap this to show/hide them together.
  lv_obj_t* btn_debug_toggle = lv_btn_create(top);
  lv_obj_set_size(btn_debug_toggle, 40, 40);
  lv_obj_align(btn_debug_toggle, LV_ALIGN_RIGHT_MID, -10, 0);
  lv_obj_set_style_bg_color(btn_debug_toggle, COL_IDLE_BTN, 0);
  lv_obj_set_style_bg_color(btn_debug_toggle, lv_color_darken(COL_IDLE_BTN, 40), LV_STATE_PRESSED);
  lv_obj_set_style_radius(btn_debug_toggle, 6, 0);
  lv_obj_t* lbl_debug_toggle = lv_label_create(btn_debug_toggle);
  lv_label_set_text(lbl_debug_toggle, LV_SYMBOL_SETTINGS);
  lv_obj_set_style_text_color(lbl_debug_toggle, COL_TEXT, 0);
  lv_obj_center(lbl_debug_toggle);
  lv_obj_add_event_cb(btn_debug_toggle, [](lv_event_t* e) {
    bool nowHidden = !lv_obj_has_flag(lbl_debug, LV_OBJ_FLAG_HIDDEN);
    if (nowHidden) {
      lv_obj_add_flag(lbl_debug, LV_OBJ_FLAG_HIDDEN);
      lv_obj_add_flag(lbl_usblog, LV_OBJ_FLAG_HIDDEN);
    } else {
      lv_obj_clear_flag(lbl_debug, LV_OBJ_FLAG_HIDDEN);
      lv_obj_clear_flag(lbl_usblog, LV_OBJ_FLAG_HIDDEN);
    }
  }, LV_EVENT_CLICKED, NULL);

  // 4x4 grid
  lv_obj_t* grid = lv_obj_create(scr);
  lv_obj_set_size(grid, DISPLAY_W, 312);
  lv_obj_set_pos(grid, 0, 105);
  lv_obj_set_style_bg_color(grid, COL_BG, 0);
  lv_obj_set_style_border_width(grid, 0, 0);
  lv_obj_set_style_pad_all(grid, 8, 0);
  lv_obj_set_style_pad_gap(grid, 6, 0);
  lv_obj_clear_flag(grid, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_layout(grid, LV_LAYOUT_GRID);
  static lv_coord_t cols[] = { LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST };
  static lv_coord_t rows[] = { LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST };
  lv_obj_set_grid_dsc_array(grid, cols, rows);

  for (int i = 0; i < PRESETS_PER_PAGE; i++) {
    lv_obj_t* btn = lv_btn_create(grid);
    lv_obj_set_style_bg_color(btn, COL_IDLE_BTN, 0);
    lv_obj_set_style_bg_color(btn, lv_color_darken(COL_IDLE_BTN, 50), LV_STATE_PRESSED);
    lv_obj_set_style_radius(btn, 8, 0);
    lv_obj_set_grid_cell(btn, LV_GRID_ALIGN_STRETCH, i % BUTTONS_PER_ROW, 1,
                              LV_GRID_ALIGN_STRETCH, i / BUTTONS_PER_ROW, 1);
    lv_obj_add_event_cb(btn, presetButtonCb, LV_EVENT_CLICKED, (void*)(intptr_t)i);
    lv_obj_add_event_cb(btn, presetButtonLongPressCb, LV_EVENT_LONG_PRESSED, (void*)(intptr_t)i);
    lv_obj_t* lbl = lv_label_create(btn);
    lv_label_set_long_mode(lbl, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(lbl, lv_pct(100));
    lv_obj_set_style_text_color(lbl, COL_TEXT, 0);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_align(lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(lbl, LV_ALIGN_CENTER, 0, 0);
    preset_buttons[i]    = btn;
    preset_btn_labels[i] = lbl;
  }

  // Nav bar
  lv_obj_t* nav = lv_obj_create(scr);
  lv_obj_set_size(nav, DISPLAY_W, 60);
  lv_obj_set_pos(nav, 0, DISPLAY_H - 60);
  lv_obj_set_style_bg_color(nav, COL_PANEL, 0);
  lv_obj_set_style_border_width(nav, 0, 0);
  lv_obj_set_style_radius(nav, 0, 0);
  lv_obj_clear_flag(nav, LV_OBJ_FLAG_SCROLLABLE);

  btn_prev_page = lv_btn_create(nav);
  lv_obj_set_size(btn_prev_page, 160, 48);
  lv_obj_align(btn_prev_page, LV_ALIGN_LEFT_MID, 10, 0);
  lv_obj_set_style_bg_color(btn_prev_page, COL_IDLE_BTN, 0);
  lv_obj_set_style_bg_color(btn_prev_page, lv_color_darken(COL_IDLE_BTN, 40), LV_STATE_PRESSED);
  lv_obj_add_event_cb(btn_prev_page, prevPageCb, LV_EVENT_CLICKED, NULL);
  lv_obj_t* lp = lv_label_create(btn_prev_page);
  lv_label_set_text(lp, LV_SYMBOL_LEFT " Prev");
  lv_obj_center(lp);

  lbl_page = lv_label_create(nav);
  lv_obj_align(lbl_page, LV_ALIGN_CENTER, 0, 0);
  lv_obj_set_style_text_color(lbl_page, COL_DIM, 0);
  lv_obj_set_style_text_font(lbl_page, &lv_font_montserrat_16, 0);

  btn_next_page = lv_btn_create(nav);
  lv_obj_set_size(btn_next_page, 160, 48);
  lv_obj_align(btn_next_page, LV_ALIGN_RIGHT_MID, -10, 0);
  lv_obj_set_style_bg_color(btn_next_page, COL_IDLE_BTN, 0);
  lv_obj_set_style_bg_color(btn_next_page, lv_color_darken(COL_IDLE_BTN, 40), LV_STATE_PRESSED);
  lv_obj_add_event_cb(btn_next_page, nextPageCb, LV_EVENT_CLICKED, NULL);
  lv_obj_t* ln = lv_label_create(btn_next_page);
  lv_label_set_text(ln, "Next " LV_SYMBOL_RIGHT);
  lv_obj_center(ln);

  // ── On-screen debug readout ─────────────────────────────────────────────
  // Small overlay box, top-right, showing USB connection state and the last
  // few raw MIDI bytes seen — lets you debug without a UART connection.
  // Hidden by default; tap the gear button in the top bar to show it.
  lbl_debug = lv_label_create(scr);
  lv_label_set_text(lbl_debug, "DEBUG: waiting...");
  lv_obj_set_style_text_color(lbl_debug, lv_color_hex(0x00FF00), 0);
  lv_obj_set_style_text_font(lbl_debug, &lv_font_montserrat_14, 0);
  lv_obj_set_style_bg_color(lbl_debug, lv_color_hex(0x000000), 0);
  lv_obj_set_style_bg_opa(lbl_debug, LV_OPA_70, 0);
  lv_obj_set_style_pad_all(lbl_debug, 6, 0);
  lv_obj_set_width(lbl_debug, 260);
  lv_label_set_long_mode(lbl_debug, LV_LABEL_LONG_WRAP);
  lv_obj_align(lbl_debug, LV_ALIGN_TOP_RIGHT, -4, 104);  // just under the top bar
  lv_obj_add_flag(lbl_debug, LV_OBJ_FLAG_HIDDEN);

  // ── USB enumeration log panel ───────────────────────────────────────────
  // Shows the most recent lines from onScreenLog() — populated by the
  // patched USBConnection.cpp during device enumeration. This is what
  // reveals the Nano Cortex's actual interface/descriptor layout without
  // needing UART access. Scrollable since there can be many lines.
  // Hidden by default; tap the gear button in the top bar to show it.
  lbl_usblog = lv_label_create(scr);
  lv_label_set_text(lbl_usblog, "USB LOG: waiting for device...");
  lv_obj_set_style_text_color(lbl_usblog, lv_color_hex(0x00CCFF), 0);
  lv_obj_set_style_text_font(lbl_usblog, &lv_font_montserrat_14, 0);
  lv_obj_set_style_bg_color(lbl_usblog, lv_color_hex(0x000000), 0);
  lv_obj_set_style_bg_opa(lbl_usblog, LV_OPA_80, 0);
  lv_obj_set_style_pad_all(lbl_usblog, 6, 0);
  lv_obj_set_width(lbl_usblog, 380);
  lv_obj_set_height(lbl_usblog, 220);
  lv_label_set_long_mode(lbl_usblog, LV_LABEL_LONG_WRAP);
  lv_obj_align(lbl_usblog, LV_ALIGN_BOTTOM_RIGHT, -4, -50);  // above the nav bar
  lv_obj_add_flag(lbl_usblog, LV_OBJ_FLAG_HIDDEN);

  refreshButtonPage();
}

// ─── Idle "now playing" screen ────────────────────────────────────────────────
void hideIdleScreen();  // forward declaration (used inside lambda below)

void buildIdleScreen() {
  idle_screen = lv_obj_create(lv_scr_act());
  lv_obj_set_size(idle_screen, DISPLAY_W, DISPLAY_H);
  lv_obj_set_pos(idle_screen, 0, 0);
  lv_obj_set_style_bg_color(idle_screen, COL_BG, 0);
  lv_obj_set_style_bg_opa(idle_screen, LV_OPA_COVER, 0);
  lv_obj_set_style_border_width(idle_screen, 0, 0);
  lv_obj_set_style_radius(idle_screen, 0, 0);
  lv_obj_clear_flag(idle_screen, LV_OBJ_FLAG_SCROLLABLE);
  // Allow zoomed children to draw beyond this container's own bounds
  // (it's full-screen anyway, so there's nothing to clip against in practice)
  lv_obj_set_style_clip_corner(idle_screen, false, 0);

  idle_lbl_num = lv_label_create(idle_screen);
  lv_label_set_text(idle_lbl_num, "-");
  lv_obj_set_style_text_color(idle_lbl_num, COL_ACCENT, 0);
  lv_obj_set_style_text_font(idle_lbl_num, &lv_font_montserrat_30, 0);
  lv_obj_align(idle_lbl_num, LV_ALIGN_CENTER, 0, -60);

  idle_lbl_name = lv_label_create(idle_screen);
  lv_label_set_text(idle_lbl_name, "Connect Nano Cortex via USB");
  lv_obj_set_style_text_color(idle_lbl_name, COL_TEXT, 0);
  // Custom 90px bold font — genuinely large glyphs, no scaling tricks needed.
  // For long preset names we fall back to Montserrat 48 (set dynamically in
  // updateIdleScreenContent) so they still fit on screen rather than
  // overflowing or wrapping into something unreadable.
  lv_obj_set_style_text_font(idle_lbl_name, &lv_font_liberation_180, 0);
  lv_obj_set_width(idle_lbl_name, DISPLAY_W - 40);
  lv_obj_set_style_text_align(idle_lbl_name, LV_TEXT_ALIGN_CENTER, 0);
  lv_label_set_long_mode(idle_lbl_name, LV_LABEL_LONG_CLIP);  // allow horizontal overflow at this size, no wrapping
  lv_obj_align(idle_lbl_name, LV_ALIGN_CENTER, 0, 20);

  // Any touch anywhere on the idle screen returns to the preset grid
  lv_obj_add_event_cb(idle_screen, [](lv_event_t* e) {
    lastTouchMs = millis();
    hideIdleScreen();
  }, LV_EVENT_CLICKED, NULL);

  lv_obj_add_flag(idle_screen, LV_OBJ_FLAG_HIDDEN);
}

void updateIdleScreenContent() {
  const char* nameText;
  if (currentPreset < 0) {
    lv_label_set_text(idle_lbl_num,  "-");
    nameText = "Connect Nano Cortex via USB";
    lv_label_set_text(idle_lbl_name, nameText);
    lv_obj_set_style_text_font(idle_lbl_name, &lv_font_montserrat_30, 0);
  } else {
    char numBuf[10];
    snprintf(numBuf, sizeof(numBuf), "PC %d", currentPreset);
    lv_label_set_text(idle_lbl_num,  numBuf);
    nameText = presetNames[currentPreset];
    lv_label_set_text(idle_lbl_name, nameText);
    // Always use the big font now — pick short preset names (<= ~9 chars)
    // to keep them on screen; longer ones will simply run off the edges.
    lv_obj_set_style_text_font(idle_lbl_name, &lv_font_liberation_180, 0);
  }
}

void showIdleScreen() {
  if (idleScreenShown) return;
  idleScreenShown = true;
  updateIdleScreenContent();
  lv_obj_clear_flag(idle_screen, LV_OBJ_FLAG_HIDDEN);
  lv_obj_move_foreground(idle_screen);
}

void hideIdleScreen() {
  if (!idleScreenShown) return;
  idleScreenShown = false;
  lv_obj_add_flag(idle_screen, LV_OBJ_FLAG_HIDDEN);
}

// ─── setup() ─────────────────────────────────────────────────────────────────
void setup() {
  esp_log_set_vprintf(onScreenLog);
  esp_log_level_set("USB_HOST", ESP_LOG_DEBUG);
  esp_log_level_set("HUB", ESP_LOG_DEBUG);

  Serial.begin(115200);

  Serial.println("Initializing board");
  Board *board = new Board();
  board->init();

  // Enable bounce buffer to eliminate RGB LCD flicker.
  // This keeps a small portion of the frame buffer in SRAM so the LCD DMA
  // isn't competing with the CPU for PSRAM bandwidth on every scanline.
  // The buffer size is frameWidth * 10 pixels * 2 bytes — about 16KB of SRAM.
#if ESP_PANEL_DRIVERS_BUS_ENABLE_RGB && CONFIG_IDF_TARGET_ESP32S3
  {
    auto lcd     = board->getLCD();
    auto lcd_bus = lcd->getBus();
    if (lcd_bus->getBasicAttributes().type == ESP_PANEL_BUS_TYPE_RGB) {
      static_cast<BusRGB *>(lcd_bus)->configRGB_BounceBufferSize(
          lcd->getFrameWidth() * 10);
    }
  }
#endif

  assert(board->begin());

  // ── CRITICAL: select USB mode on the shared USB/CAN pins ──────────────────
  // This board has a hardware mux (FSUSB42UMX) on EXIO5 of the CH422G IO
  // expander, controlled separately from the ESP32-S3's own TinyUSB mode.
  //   USB_SEL HIGH -> routes the shared pins to CAN_TX/CAN_RX, USB disabled
  //   USB_SEL LOW  -> routes the shared pins to USB data, CAN disabled
  // Without this, the OTG port has no electrical path to the Nano Cortex
  // regardless of cable/adapter quality or TinyUSB host-mode init succeeding.
  {
    auto expander = board->getIO_Expander();
    if (expander) {
      const uint8_t USB_SEL_PIN = 5;  // EXIO5 on CH422G
      expander->getBase()->pinMode(USB_SEL_PIN, OUTPUT);
      expander->getBase()->digitalWrite(USB_SEL_PIN, LOW);  // LOW = USB mode
      usbSelOk = true;
      Serial.println("USB_SEL set LOW (USB mode enabled on shared pins)");
    } else {
      usbSelOk = false;
      Serial.println("WARNING: could not get IO expander to set USB_SEL!");
    }
  }

  Serial.println("Initializing LVGL");
  lvgl_port_init(board->getLCD(), board->getTouch());

  Serial.println("Creating UI");
  loadPresetNames();
  lvgl_port_lock(-1);
  buildUI();
  buildIdleScreen();
  buildRenamePopup();
  lvgl_port_unlock();
  lastTouchMs = millis();

  // Reset the idle timer on ANY touch press, anywhere on the main screen
  // (preset buttons, nav buttons, etc.) — simplest way to catch all input
  // without adding a callback to every single widget.
  lvgl_port_lock(-1);
  lv_obj_add_event_cb(lv_scr_act(), [](lv_event_t* e) {
    lastTouchMs = millis();
  }, LV_EVENT_PRESSED, NULL);
  lvgl_port_unlock();

  // ── USB MIDI host ─────────────────────────────────────────────────────────
  midiHandler.addTransport(&usbHost);
  bool initResult = usbHost.begin();
  usbInitOk = initResult;
  midiHandler.begin();

  Serial.println("Ready. Plug Nano Cortex into the OTG cable.");
}

// ─── loop() ──────────────────────────────────────────────────────────────────
void loop() {
  midiHandler.task();

  // Connection status
  bool connected = usbHost.isConnected();
  static bool lastConnected = false;
  if (connected != lastConnected) {
    lastConnected = connected;
    lvgl_port_lock(-1);
    if (connected) {
      lv_label_set_text(lbl_status, LV_SYMBOL_OK " MIDI OK");
      lv_obj_set_style_text_color(lbl_status, COL_OK, 0);
    } else {
      lv_label_set_text(lbl_status, LV_SYMBOL_CLOSE " No MIDI");
      lv_obj_set_style_text_color(lbl_status, COL_ACCENT, 0);
      currentPreset = -1;
      lv_label_set_text(lbl_preset_num,  "-");
      lv_label_set_text(lbl_preset_name, "Connect Nano Cortex via USB");
      refreshButtonPage();
    }
    lvgl_port_unlock();
  }

  // ── Debug readout: connection + queue size, refreshed a few times/sec ─────
  // This alone tells you whether usbHost ever sees the device at all, even
  // before any MIDI message has arrived — the most important first signal.
  static uint32_t lastDebugUpdate = 0;
  static char debugBuf[220];
  if (millis() - lastDebugUpdate > 300) {
    lastDebugUpdate = millis();
    int queueLen = midiHandler.getQueue().size();
    snprintf(debugBuf, sizeof(debugBuf),
             "DEBUG\nUSB_SEL set: %s\nhost init: %s\nUSB connected: %s\nQueue length: %d\nLast event idx: %d\nUptime: %lus",
             usbSelOk ? "OK" : "FAILED",
             usbInitOk ? "OK" : "FAILED",
             connected ? "YES" : "no",
             queueLen,
             lastEventIdx,
             millis() / 1000);
    lvgl_port_lock(-1);
    lv_label_set_text(lbl_debug, debugBuf);
    lvgl_port_unlock();
  }

  // ── USB enumeration log panel: shows lines from onScreenLog() ─────────────
  // This is populated by the patched USBConnection.cpp during device
  // enumeration (interface classes, claim attempts, endpoint discovery).
  // Only redraw when the log actually has new content, to avoid unnecessary
  // LVGL work — track the count we last rendered.
  static int lastRenderedLogCount = -1;
  if (onScreenLogCount() != lastRenderedLogCount) {
    lastRenderedLogCount = onScreenLogCount();
    static char logBuf[ONSCREEN_LOG_MAX_LINES * ONSCREEN_LOG_LINE_LEN];
    logBuf[0] = '\0';
    strcat(logBuf, "USB LOG (tap to hide)\n");
    int n = onScreenLogCount();
    // Show most recent lines last (natural reading order), but if there are
    // more lines than fit comfortably, only show the most recent ~10.
    int startIdx = (n > 10) ? (n - 10) : 0;
    for (int i = startIdx; i < n; i++) {
      strncat(logBuf, onScreenLogGet(i), sizeof(logBuf) - strlen(logBuf) - 2);
      strcat(logBuf, "\n");
    }
    lvgl_port_lock(-1);
    lv_label_set_text(lbl_usblog, logBuf);
    lvgl_port_unlock();
  }

  // Incoming PC messages from the pedal (e.g. when you change preset on foot)
  for (const auto& ev : midiHandler.getQueue()) {
    if (ev.index <= lastEventIdx) continue;
    lastEventIdx = ev.index;

    // Log every raw event we see, regardless of type, so you can confirm
    // bytes are arriving even if our PC-parsing logic below is wrong.
    char eventBuf[180];
    snprintf(eventBuf, sizeof(eventBuf),
             "DEBUG\nLast raw event:\nstatusCode=0x%02X\nnoteNumber=%d\nvelocity=%d\nidx=%d",
             ev.statusCode, ev.noteNumber, ev.velocity, ev.index);
    lvgl_port_lock(-1);
    lv_label_set_text(lbl_debug, eventBuf);
    lvgl_port_unlock();

    if (ev.statusCode == MIDI_PROGRAM_CHANGE) {
      uint8_t pc = (uint8_t)ev.noteNumber;
      if (pc < 64) {
        lvgl_port_lock(-1);
        applyPreset(pc);
        lvgl_port_unlock();
      } else if (pc == 70 || pc == 71) {
        // PC70 = "go to previous preset", PC71 = "go to next preset".
        // These aren't real preset numbers — they're a remote step command
        // (e.g. from a footswitch sending fixed PCs). Respond by sending out
        // the actual PC for current preset ± 1 and updating our own display.
        if (currentPreset >= 0) {
          int step = (pc == 70) ? -1 : 1;
          int newPc = currentPreset + step;
          if (newPc < 0) newPc = 0;
          if (newPc > 63) newPc = 63;
          midiHandler.sendProgramChange(MIDI_CHANNEL, (uint8_t)newPc);
          lvgl_port_lock(-1);
          applyPreset(newPc);
          lvgl_port_unlock();
        }
      }
    }
  }

  // ── Idle "now playing" screen ─────────────────────────────────────────────
  // Skip while the rename popup is open (renameTargetPc >= 0) so it doesn't
  // yank you back to the idle screen mid-edit.
  if (!idleScreenShown && renameTargetPc < 0 && (millis() - lastTouchMs > IDLE_TIMEOUT_MS)) {
    lvgl_port_lock(-1);
    showIdleScreen();
    lvgl_port_unlock();
  }

  delay(5);
}
