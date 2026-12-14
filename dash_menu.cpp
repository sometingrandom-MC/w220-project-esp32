#include <Arduino.h>
#include <config.h>
#include <car.h>
#include <can_bus.h>
#include <dash_menu.h>

// ===================================================================
// DASH MENU: our pages on the nav page of the dash.
// Each page = a top line (title on the left, short info on the right, 20 characters)
// and a big line (the main value, 10 characters, capitals only).
// To add a page: add it to the enum, give it a case in buildPage (and in pageAction if it does something).
// ===================================================================

enum MenuPage { PAGE_SPEED, PAGE_RPM, PAGE_COOLANT, PAGE_BATTERY, PAGE_INVERTER, PAGE_WINDOWS, PAGE_SUNSHADE, PAGE_HEADRESTS };

// The order the pages come in when you tap down (up goes backwards). Move a line to reorder, delete one to hide
// that page. The first one is where the menu starts and where hang up goes back to.
static const MenuPage pageOrder[] = {
  PAGE_SPEED,
  PAGE_WINDOWS,
  PAGE_SUNSHADE,
  PAGE_BATTERY,
  PAGE_INVERTER,
  PAGE_HEADRESTS,
  PAGE_RPM,
  PAGE_COOLANT,
};
static const int PAGE_COUNT = sizeof(pageOrder) / sizeof(pageOrder[0]);
static int pageSlot = 0;  // where we are in pageOrder

static int page = pageOrder[0];  // the page showing
static int sunshadeLast = 0;             // last sunshade command we sent: 0 none, 1 up, 2 down (its real position isn't on the bus)
static uint8_t holdButton = 0;           // up or down pressed on the nav page, waiting to see if it's a tap or a hold
static unsigned long holdStart = 0;
static bool holdFired = false;           // the hold action already ran for this press
static const char *actionResult = "";    // shown on the top right for a moment after answer ("SENT", "BUSY"...)
static unsigned long actionResultUntil = 0;
static void (*changeHandler)() = nullptr;

// What we last wrote to the dash, so we only send changes
static char shownTitle[21];
static char shownBody[11];
static bool titleShown = false;          // false = must (re)write it
static bool bodyShown = false;
static bool urgent = false;              // a button was pressed: redraw now, skip the update limit
static unsigned long lastWrite = 0;
static unsigned long lastFullRedraw = 0;

// The write in flight: only counted as shown once the cluster acks it
static int pendingLine = 0;              // 0 = none, 1 = title, 2 = body
static char pendingText[21];
static unsigned long retryAt = 0;        // after a failed write: wait until then

// Door popup: takes over the menu while a door, the trunk or the hood is open
static bool popupActive = false;
static uint8_t lastOpen = 0;             // what was open last loop, to spot something newly opened
#define POPUP_DOOR_BITS (DOOR_DRIVER_FRONT | DOOR_PASSENGER_FRONT | DOOR_DRIVER_REAR | DOOR_PASSENGER_REAR | DOOR_TRUNK | DOOR_HOOD)

void dashMenuSetChangeHandler(void (*handler)()) { changeHandler = handler; }

static void makeCentredTitle(char *out, const char *text);

// Top line: name on the left, status on the right. No status = name centred.
static void makeTitle(char *out, const char *name, const char *info) {
  if (info[0] == 0) { makeCentredTitle(out, name); return; }
  snprintf(out, 21, "%-*s%s", 20 - (int)strlen(info), name, info);
}

// Big line: centred in 10 characters (the clear command blanks the rest, so only pad the left)
static void makeBody(char *out, const char *text) {
  int pad = (10 - (int)strlen(text)) / 2;
  if (pad < 0) pad = 0;
  snprintf(out, 11, "%*s%s", pad, "", text);
}

// Top line centred in 20 characters (for the popup, which has no title/info split)
static void makeCentredTitle(char *out, const char *text) {
  int pad = (20 - (int)strlen(text)) / 2;
  if (pad < 0) pad = 0;
  snprintf(out, 21, "%*s%-*s", pad, "", 20 - pad, text);
}

// Big line: always OPEN. Top line: what's open. One thing: in words ("DRIVER DOOR", "TRUNK").
// Several: their names if they fit in 20 characters ("TRUNK HOOD"), otherwise short names ("FL RL TR HD").
// Left-hand drive: driver = front left.
static void buildDoorPopup(char *title, char *body, uint8_t open) {
  static const struct { uint8_t bit; const char *shortName; const char *name; const char *single; } parts[] = {
    {DOOR_DRIVER_FRONT,    "FL", "DRIVER",     "DRIVER DOOR"},
    {DOOR_PASSENGER_FRONT, "FR", "PASSENGER",  "PASSENGER DOOR"},
    {DOOR_DRIVER_REAR,     "RL", "REAR LEFT",  "REAR LEFT DOOR"},
    {DOOR_PASSENGER_REAR,  "RR", "REAR RIGHT", "REAR RIGHT DOOR"},
    {DOOR_TRUNK,           "TR", "TRUNK",      "TRUNK"},
    {DOOR_HOOD,            "HD", "HOOD",       "HOOD"},
  };
  char list[64] = "";
  if (__builtin_popcount(open) == 1) {
    for (auto &p : parts) if (open & p.bit) strcpy(list, p.single);
  } else {
    for (auto &p : parts) {               // long names first
      if (!(open & p.bit)) continue;
      if (list[0]) strcat(list, " ");
      strcat(list, p.name);
    }
    if (strlen(list) > 20) {              // too long: short names (all six = 17 characters)
      list[0] = '\0';
      for (auto &p : parts) {
        if (!(open & p.bit)) continue;
        if (list[0]) strcat(list, " ");
        strcat(list, p.shortName);
      }
    }
  }
  makeCentredTitle(title, list);
  makeBody(body, "OPEN");
}

// Fills in the text for the current page (or the door popup)
static void buildPage(char *title, char *body) {
  char value[16];
  if (popupActive) {
    buildDoorPopup(title, body, car.doors & POPUP_DOOR_BITS);
    return;
  }
  switch (page) {
    case PAGE_BATTERY: {
      float volts = car.canBatteryVoltage;  // what the car reports on CAN (0x000 byte 2), 0.1 V steps
      const char *state = car.engineRunning ? "CHARGING"
                        : (volts > 0 && volts < INVERTER_EMERGENCY_THRESHOLD) ? "LOW"
                        : "RESTING";
      makeTitle(title, "BATTERY", state);
      if (volts > 0) snprintf(value, sizeof(value), "%.1f V", volts);
      else snprintf(value, sizeof(value), "--.- V");
      makeBody(body, value);
      break;
    }
    case PAGE_INVERTER:
      makeTitle(title, "INVERTER", car.getAutomaticState() ? "AUTO" : "MANUAL");
      makeBody(body, car.getInverterState() ? "ON" : "OFF");
      break;
    case PAGE_WINDOWS: {  // hold up = auto close all, hold down = auto open all, voice = reopen to where they were
      makeTitle(title, "WINDOWS", canWindowBusy() ? "MOVING" : "HOLD UP/DN");
      int most = -1;  // the most-open window, % (-1 = no data yet)
      for (int i = 0; i < 4; i++) if (car.windowOpen[i] != 0xFF && car.windowOpen[i] > most) most = car.windowOpen[i];
      if (most < 0) snprintf(value, sizeof(value), "--");
      else if (most == 0) snprintf(value, sizeof(value), "CLOSED");
      else snprintf(value, sizeof(value), "%d%%", most);
      makeBody(body, value);
      break;
    }
    case PAGE_SUNSHADE: {  // hold up = raise, hold down = lower
      bool showResult = (long)(millis() - actionResultUntil) < 0;
      makeTitle(title, "SUNSHADE", showResult ? actionResult : "HOLD UP/DN");
      makeBody(body, sunshadeLast == 1 ? "UP" : sunshadeLast == 2 ? "DOWN" : "--");  // last command (real position isn't on the bus)
      break;
    }
    case PAGE_SPEED:  // speed in mph, whole numbers (no action)
      makeTitle(title, "SPEED", "");
      snprintf(value, sizeof(value), "%d MPH", (int)(car.speedKmh * 0.621371f + 0.5f));
      makeBody(body, value);
      break;
    case PAGE_RPM:  // engine speed, rounded to 50 so idle jitter doesn't rewrite it constantly (0 with the engine off)
      makeTitle(title, "RPM", "");
      snprintf(value, sizeof(value), "%d", (car.rpm + 25) / 50 * 50);
      makeBody(body, value);
      break;
    case PAGE_COOLANT:  // coolant temperature in C (0x002 byte 4, "probably coolant")
      makeTitle(title, "COOLANT TEMP", "");
      if (car.coolantTemp == -128) snprintf(value, sizeof(value), "-- C");
      else snprintf(value, sizeof(value), "%d C", car.coolantTemp);
      makeBody(body, value);
      break;
    case PAGE_HEADRESTS: {  // hold up or down = fold
      bool showResult = (long)(millis() - actionResultUntil) < 0;
      makeTitle(title, "REAR HEADRESTS", showResult ? actionResult : "HOLD");
      makeBody(body, "FOLD");
      break;
    }
  }
}

// Shows a panel button's result on the top right for a few seconds
static void showActionResult(const char *status) {
  actionResult = status[0] == 'E' ? (strstr(status, "busy") ? "BUSY" : "ERROR") : "SENT";
  actionResultUntil = millis() + DASH_MENU_RESULT_MS;
}

// Holding up or down on a page (button = WHEEL_UP or WHEEL_DOWN)
static void pageAction(uint8_t button) {
  switch (page) {
    case PAGE_INVERTER:  // up = automatic mode on/off, down = inverter on/off (like the app: switching it by hand ends auto)
      if (button == WHEEL_UP) {
        car.setAutomaticState(!car.getAutomaticState());  // turning auto on: the sketch's loop switches it to match the voltage
      } else {
        car.setInverterState(!car.getInverterState());
        car.setAutomaticState(false);
      }
      if (changeHandler) changeHandler();
      break;
    case PAGE_SUNSHADE: {  // up raises, down lowers
      int next = button == WHEEL_UP ? 1 : 2;
      const char *status = canPanelButton(next == 1 ? PANEL_SUNSHADE_UP : PANEL_SUNSHADE_DOWN);
      if (status[0] != 'E') sunshadeLast = next;
      showActionResult(status);
      break;
    }
    case PAGE_WINDOWS:  // hold up = close all, hold down = open all; both run by themselves, like the app's buttons
      canWindowMove(4, button == WHEEL_UP ? 2 : 1);
      break;
    case PAGE_HEADRESTS:
      showActionResult(canPanelButton(PANEL_HEADRESTS));
      break;
    default:
      break;  // no action on this page
  }
}

static void handleButtons() {
  uint8_t pressPage;
  uint8_t presses = canTakeWheelPresses(&pressPage);
  if (!presses || pressPage != 0x03) return;  // only while the nav page shows (elsewhere the buttons are the radio's)
  if (popupActive) {                           // any button closes the popup; the menu comes back where it was
    popupActive = false;
    holdButton = 0;
    urgent = true;
    return;
  }
  if (page == PAGE_WINDOWS) {
    if (canWindowBusy()) { canWindowMove(4, 4); holdButton = 0; return; }  // any button stops a window move
    if (presses & WHEEL_VOICE) canWindowMove(4, 3);                        // restore, like the app's dir 3
  }
  // Up/down: decided on release (tap = flip page) or after DASH_MENU_HOLD_MS (hold = the page's action), in checkHold
  if (presses & (WHEEL_UP | WHEEL_DOWN)) {
    holdButton = (presses & WHEEL_UP) ? WHEEL_UP : WHEEL_DOWN;
    holdStart = millis();
    holdFired = false;
  }
  if (presses & WHEEL_HANG_UP) { pageSlot = 0; page = pageOrder[0]; urgent = true; }
}


// Follows a held up/down button: a hold runs the page's action once, a tap flips the page when let go
static void checkHold() {
  if (!holdButton) return;
  unsigned long held = millis() - holdStart;
  bool down = (canWheelHeld() & holdButton) != 0 && held < DASH_MENU_HOLD_MAX_MS;  // stuck "held" = let go
  if (down) {
    if (!holdFired && held >= DASH_MENU_HOLD_MS) {
      holdFired = true;
      pageAction(holdButton);
      urgent = true;
    }
    return;
  }

  if (!holdFired) {  // let go before the hold time: a tap
    if (holdButton == WHEEL_UP) pageSlot = (pageSlot + PAGE_COUNT - 1) % PAGE_COUNT;
    else                        pageSlot = (pageSlot + 1) % PAGE_COUNT;
    page = pageOrder[pageSlot];
    urgent = true;
  }
  holdButton = 0;
}

static bool pendingWrite();

void dashMenuLoop() {
  if (!DASH_MENU_ENABLED) return;
  unsigned long now = millis();

  // Key out / car asleep: forget what's on the dash, draw everything again next time
  if (car.keyPosition == KEY_OFF || !car.canDataFresh()) {
    titleShown = bodyShown = false;
    pendingLine = 0;
    canTakeWheelPresses(nullptr);  // drop presses, so an old answer press can't switch the inverter later
    lastOpen = 0;                  // a door already open when the key goes in still pops up
    holdButton = 0;
    popupActive = false;
    return;
  }

  // Door popup: comes up when something opens (even if already dismissed for another door),
  // goes away when everything is shut or a button is pressed
  uint8_t open = car.doors & POPUP_DOOR_BITS;
  if (open & ~lastOpen) { popupActive = true; urgent = true; }
  if (open != lastOpen && popupActive) urgent = true;  // another door shut: update the popup straight away
  if (!open && popupActive) { popupActive = false; urgent = true; }
  lastOpen = open;

  handleButtons();
  checkHold();
  if (pendingWrite()) return;  // wait for the cluster's answer to our last write

  // Things that may have replaced our text: the head unit writing the nav page (e.g. "OFF" at wake-up),
  // a test text, or a lost message. Redraw everything then, and every DASH_MENU_REFRESH_MS anyway.
  bool redraw = canTakeHeadUnitNavWrite();
  if (now - lastFullRedraw > DASH_MENU_REFRESH_MS) redraw = true;
  if (redraw) { titleShown = bodyShown = false; urgent = true; lastFullRedraw = now; }  // timer restarts now, so a redraw only starts once

  char title[21], body[11];
  buildPage(title, body);
  bool titleChanged = !titleShown || strcmp(title, shownTitle) != 0;
  bool bodyChanged = !bodyShown || strcmp(body, shownBody) != 0;
  if (!titleChanged && !bodyChanged) { urgent = false; return; }

  // Value updates (voltage etc.) at most every DASH_MENU_MIN_UPDATE_MS (speed page: faster); button presses go straight away
  unsigned long minGap = ((page == PAGE_SPEED || page == PAGE_RPM) && !popupActive) ? DASH_MENU_SPEED_UPDATE_MS : DASH_MENU_MIN_UPDATE_MS;
  if (!urgent && now - lastWrite < minGap) return;
  if (retryAt != 0 && (long)(now - retryAt) < 0) return;  // a write just failed: give the bus a moment
  retryAt = 0;
  if (!canDashReady()) return;  // something else is sending; try again next loop

  // One message at a time: the title first, then the body once the title is acked
  if (titleChanged) {
    static const uint8_t titleCmd[] = {0x01};
    if (!canDashWrite(0x61, titleCmd, sizeof(titleCmd), title)) return;
    pendingLine = 1;
    strcpy(pendingText, title);
  } else {
    static const uint8_t bodyCmd[] = {0x11, 0x01, 0x00, 0x00, 0x00, 0x00};  // clear the line, then write (as the head unit does)
    if (!canDashWrite(0x62, bodyCmd, sizeof(bodyCmd), body)) return;
    pendingLine = 2;
    strcpy(pendingText, body);
  }
  lastWrite = now;
}

// Checks the write in flight. Returns true while it's still going (nothing else may be sent then).
static bool pendingWrite() {
  if (pendingLine == 0) return false;
  int result = canDashWriteResult();
  if (result == 0) return true;  // still going
  if (result == 1) {             // the cluster acked it: now it's really on the dash
    if (pendingLine == 1) { strcpy(shownTitle, pendingText); titleShown = true; }
    else                  { strcpy(shownBody, pendingText);  bodyShown = true; }
  } else {                       // failed: leave it "not shown" so it's sent again shortly
    retryAt = millis() + DASH_MENU_RETRY_MS;
  }
  pendingLine = 0;
  return false;
}
