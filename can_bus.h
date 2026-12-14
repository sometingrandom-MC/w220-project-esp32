#pragma once
#include <stdint.h>

void canBegin();
void canPoll();
void canToggleDump();
bool canBusAsleep();
void canPrepareForSleep();

// CAN sniffer: reports frames whose data changed, for finding new signals
#define CAN_SNIFF_OFF 0xFFFFFFFF  // sniffer off
#define CAN_SNIFF_ALL 0xFFFFFFFE  // every ID
void canSetSniffId(uint32_t id);                       // OFF, ALL or one CAN ID
uint32_t canGetSniffId();
void canSetSniffHandler(void (*handler)(const char *text));  // gets "304#80000000"

// CAN sending: "210#800020,000020" = ID, then one hex data part per frame, sent CAN_SEND_GAP_MS apart.
// Returns the first status text ("QUEUED" or "ERR ..."); later results go to the status handler.
const char *canRequestSend(const char *text);
void canSetSendStatusHandler(void (*handler)(const char *text));  // gets "DONE ..." / "ERR ..."

// Press-and-hold seat movement: seat 0 = driver, 1 = passenger; dir 0 = stop, 1 = forward, 2 = backward.
// Repeat every ~100 ms while held; the seat stops if calls stop for CAN_HOLD_TIMEOUT_MS.
const char *canSeatMove(uint8_t seat, uint8_t dir);

// Automatic windows, the same for the app and the dash menu. window 0 = driver, 1 = passenger, 2 = rear (0x40),
// 3 = rear (0x80), 4 = all four. dir 1 = down, 2 = up (key in: the climate's close-all, which saves the positions),
// 3 = restore (the climate reopens all windows to where the last close-all found them), 4 = stop, 0 = ignored
// (the app's button release). A move runs by itself until the windows stop; repeating the same write doesn't restart it.
// Key out = 0x042 + 0x041 (like the key's infrared), key in = 0x250 (like the climate). Not at the same time as a seat.
const char *canWindowMove(uint8_t window, uint8_t dir);
bool canWindowBusy();  // an automatic window move is running
#define WINDOW_DRIVER    0x10
#define WINDOW_PASSENGER 0x20
#define WINDOW_REAR_A    0x40  // 0x172
#define WINDOW_REAR_B    0x80  // 0x173

// A short press of one button on the 0x006 switch panel (a copy of the live 0x006 with that button's bit changed)
enum PanelButton {
  PANEL_LOCK = 1, PANEL_UNLOCK, PANEL_SUNSHADE_UP, PANEL_SUNSHADE_DOWN, PANEL_HEADRESTS,
  PANEL_AIRMATIC_RAISE, PANEL_AIRMATIC_LOWER, PANEL_DAMPING_FIRMER, PANEL_DAMPING_SOFTER,
  PANEL_BUTTON_LAST = PANEL_DAMPING_SOFTER
};
const char *canPanelButton(uint8_t button);
const char *canLockDoors(bool lock);  // = canPanelButton(PANEL_LOCK / PANEL_UNLOCK)
const char *canKeyLock(bool lock);    // like the key in the driver's door lock (0x041): also arms / disarms the alarm

// Flash the turn signals 1-3 times (0x005, the lock module's confirmation flash). Not while the engine runs.
const char *canFlashSignals(uint8_t count);


// Dash text test: "62/110100000000/HELLO" = address / format bytes (hex, may be empty) / text (\xx = raw byte).
// Sent on the cluster's text channel (0x328) with the cluster's own numbering; the results ("ACK B3 ok",
// "ERR no ack" ...) go to the dash status handler. Addresses: 61/62 nav title/body, 11/12 audio.
const char *canDashText(const char *text);
void canSetDashStatusHandler(void (*handler)(const char *text));

// For the dash menu (dash_menu.cpp):
bool canDashReady();  // a write can be queued now (bus awake, nothing else sending, no test text showing)
bool canDashWrite(uint8_t addr, const uint8_t *prefix, int prefixLen, const char *text);  // false = not ready
int canDashWriteResult();  // the last canDashWrite: 0 = still going, 1 = the cluster acked it, -1 = failed
// Steering-wheel buttons pressed since the last call (WHEEL_* bits), and the page they were pressed on
#define WHEEL_UP      0x04
#define WHEEL_DOWN    0x08
#define WHEEL_PLUS    0x10  // also changes the radio volume
#define WHEEL_MINUS   0x20  // also changes the radio volume
#define WHEEL_HANG_UP 0x40  // shows a "function not available" popup
#define WHEEL_ANSWER  0x80  // shows a "function not available" popup
#define WHEEL_VOICE   0x02  // shows a "function not available" popup
uint8_t canTakeWheelPresses(uint8_t *page);
uint8_t canWheelHeld();  // WHEEL_* bits held right now
bool canTakeHeadUnitNavWrite();  // true once after the head unit wrote its own nav page text (e.g. "OFF" at wake-up)
