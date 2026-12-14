#include <Arduino.h>
#include <driver/twai.h>
#include <config.h>
#include <car.h>
#include <driver/gpio.h>
#include <can_bus.h>


unsigned long canFrameCount = 0;  // frames counted this second
unsigned long canLastReport = 0;  // time of last stats print
bool canDump = false;             // true = print every frame

// ===================================================================
// SNIFFER: send frames whose data changed to a handler (BLE in the sketch).
// Only changes are sent, so you see exactly what an action (door, key...) touches.
// ===================================================================

static volatile uint32_t sniffId = CAN_SNIFF_OFF;   // set from the BLE task
static volatile bool sniffReset = false;            // forget remembered frames
static void (*sniffHandler)(const char *text) = nullptr;

struct SniffEntry {   // last data seen for one ID
  uint32_t id;
  uint8_t len;
  uint8_t data[8];
};
static SniffEntry sniffSeen[CAN_SNIFF_MAX_IDS];
static int sniffSeenCount = 0;

void canSetSniffId(uint32_t id) {
  sniffId = id;
  sniffReset = true;  // so the first frame of each ID gets sent again
}

uint32_t canGetSniffId() { return sniffId; }

void canSetSniffHandler(void (*handler)(const char *text)) { sniffHandler = handler; }

// True if this frame's data differs from the last one with the same ID
static bool sniffChanged(const twai_message_t &msg) {
  int len = msg.data_length_code > 8 ? 8 : msg.data_length_code;
  for (int i = 0; i < sniffSeenCount; i++) {
    SniffEntry &e = sniffSeen[i];
    if (e.id != msg.identifier) continue;
    if (e.len == len && memcmp(e.data, msg.data, len) == 0) return false;
    e.len = len;
    memcpy(e.data, msg.data, len);
    return true;
  }
  if (sniffSeenCount < CAN_SNIFF_MAX_IDS) {  // new ID: remember it
    SniffEntry &e = sniffSeen[sniffSeenCount++];
    e.id = msg.identifier;
    e.len = len;
    memcpy(e.data, msg.data, len);
  }
  return true;  // new ID (or table full): always send
}

static void sniffFrame(const twai_message_t &msg) {
  if (sniffReset) {
    sniffReset = false;
    sniffSeenCount = 0;
  }
  uint32_t want = sniffId;
  if (want == CAN_SNIFF_OFF || sniffHandler == nullptr) return;
  if (want != CAN_SNIFF_ALL && want != msg.identifier) return;
  if (!sniffChanged(msg)) return;

  // Same text as the serial dump: "304#80000000" (max 20 chars, fits one BLE packet)
  char text[24];
  int n = snprintf(text, sizeof(text), "%03lX#", (unsigned long)msg.identifier);
  int len = msg.data_length_code > 8 ? 8 : msg.data_length_code;
  for (int i = 0; i < len; i++) {
    n += snprintf(text + n, sizeof(text) - n, "%02X", msg.data[i]);
  }
  sniffHandler(text);
}

// ===================================================================
// DECODING: turn raw CAN messages into values on `car`.
// To add a new message: copy a `case` block and change the ID
// ===================================================================
// Seat heat level byte (0x114 / 0x115 byte 0): 0x10 = min, 0x20 = max
static uint8_t seatHeatLevel(uint8_t b) {
  if (b & 0x20) return 2;  // max
  if (b & 0x10) return 1;  // min
  return 0;                // off
}

// Latest 0x006 (the switch panel with the lock button, sent every 100 ms), kept for the lock command
static uint8_t last006[8];
static uint8_t last006Len = 0;
static unsigned long last006Time = 0;

// Dash text channel (head unit -> cluster on 0x328, cluster acks on 0x262), tracked for canDashText.
// Pieces carry a sequence number 0-F that runs on across messages; the cluster's "Bn" ack = next one it wants.
static volatile uint8_t dashNextSeq = 0;     // the number the cluster wants next
static unsigned long dashLastAckTime = 0;    // when the last Bn arrived
static uint8_t dashLastAck = 0;              // that Bn byte
static unsigned long dashHeadUnitTime = 0;   // when the head unit last sent a text piece (2n/1n)
static bool dashPieceIsFirst = true;         // the head unit's next piece starts a new message (its byte 1 = address)
static volatile bool dashHeadUnitNavWrite = false;  // the nav page was written by someone else (head unit or a test text); the menu redraws over it

// Steering-wheel buttons, from the cluster's 0x262 "AF 01 <page> <buttons>" frames (presses and held),
// because those say which dash page they were pressed on. (0x330, from the wheel itself, has the same bits but no page.)
static uint8_t dashAfButtons = 0;            // buttons held in the last AF frame
static uint8_t dashWheelPresses = 0;         // buttons newly pressed, not yet taken by canTakeWheelPresses
static uint8_t dashWheelPressPage = 0xFF;    // the page those presses were made on: 01 audio, 03 nav, 05 other

static void decodeFrame(const twai_message_t &msg) {
  const uint8_t *d = msg.data;        // shorter name for the data bytes
  int len = msg.data_length_code;     // how many bytes this message has

  switch (msg.identifier) {

    case 0x000:  // Key position + battery voltage (every 100 ms)
      if (len >= 3) {
        if (d[0] & 0x40)      car.keyPosition = KEY_CRANKING;  // cranking
        else if (d[0] & 0x04) car.keyPosition = KEY_IGNITION;  // ignition on
        else if (d[0] & 0x02) car.keyPosition = KEY_ACCESSORY;  // accessory
        else                  car.keyPosition = KEY_OFF;  // off
        if (d[0] & 0x01) {
          car.keyInserted = true;
        } else {
          car.keyInserted = false;
        }
        car.canBatteryVoltage = d[2] / 10.0;        // 0x7C = 124 = 12.4 V
        car.lastCanUpdate = millis();
      }
      break;

    case 0x002:  // Speed + engine RPM (every 100 ms). All FF = engine off.
      if (len >= 2) {
        if (d[0] == 0xFF) car.speedKmh = 0;
        else              car.speedKmh = ((d[0] << 8) | d[1]) / 16.0;  // 1/16 km/h steps: 0x01CF = 463 -> 28.9 km/h
      }
      if (len >= 4) {
        if (d[2] == 0xFF) car.rpm = 0;
        else              car.rpm = (d[2] << 8) | d[3];  // two bytes -> one number
        car.engineRunning = car.rpm > 400;  // cranking stays below 400
      }
      if (len >= 5) car.coolantTemp = d[4] == 0xFF ? -128 : (int8_t)(d[4] - 40);  // probably coolant: 0x4D = 37 C
      break;

    case 0x003:  // Byte 1 = gear lever: 08 P, 87 R, 06 N, 05 D (README "Speed, gear selector and brake").
                 // Byte 2 = Airmatic: low digit = damping (active-low: F comfort, E sport 1, A sport 2),
                 // high digit = level/state (7 at start, 6 after raise, 3 after lower; not fully known)
      if (len >= 2) {
        switch (d[1] & 0x0F) {
          case 0x8: car.gear = 'P'; break;
          case 0x7: car.gear = 'R'; break;
          case 0x6: car.gear = 'N'; break;
          case 0x5: car.gear = 'D'; break;
          default:  car.gear = '?'; break;
        }
      }
      if (len >= 3) {
        uint8_t damp = d[2] & 0x0F;
        car.airmaticDamping = damp == 0x0F ? 0 : damp == 0x0E ? 1 : damp == 0x0A ? 2 : 0xFF;  // engine off reads 0x60
        car.airmaticLevel = d[2] >> 4;
      }
      break;

    case 0x014:  // Overhead control panel: byte 0 = interior lights (INTERIOR_* in car.h)
      if (len >= 1) car.interiorLights = d[0] & INTERIOR_BITS;
      break;

    case 0x028:  // Main light switch: byte 0 = LIGHT_* bits (car.h)
      if (len >= 1) car.lightSwitch = d[0];
      break;

    case 0x004:  // Doors: one bit per door in byte 0, 1 = open (see DOOR_* in car.h)
      if (len >= 1) {
        // Replace only the door bits, keep the hood bit (that comes from 0x00E)
        car.doors = (car.doors & ~DOOR_BITS_FROM_004) | (d[0] & DOOR_BITS_FROM_004);
        car.driverDoorOpen = (car.doors & DOOR_DRIVER_FRONT) != 0;
      }
      break;

    case 0x010:  // Window positions: byte 1 low digit + byte 2 = 0 (closed) .. ~800 front / ~880 rear (fully down)
    case 0x011:
    case 0x172:
    case 0x173:
      if (len >= 3) {
        int w = msg.identifier == 0x010 ? 0 : msg.identifier == 0x011 ? 1 : msg.identifier == 0x172 ? 2 : 3;
        int pos = ((d[1] & 0x0F) << 8) | d[2];
        if (pos >= 0xF00) pos = 0;                             // closed reads a hair below 0 (FFE, FFC)
        int pct = pos * 100 / (w < 2 ? 800 : 880);
        car.windowOpen[w] = pct > 100 ? 100 : pct;
      }
      break;

    case 0x00E:  // Hood: byte 0 bit 0x80 = open (found by sniffing, closing not seen yet)
      if (len >= 1) {
        if (d[0] & 0x80) car.doors |= DOOR_HOOD;
        else             car.doors &= ~DOOR_HOOD;
      }
      break;

    case 0x006:  // Switch panel (lock, sunshade, headrests, Airmatic), kept for canPanelButton:
                 // byte 0 bits set while pressed: 80 lock, 40 unlock, 20 sunshade up, 10 sunshade down, 08 headrests
                 // byte 2 bits CLEARED while pressed: 80 raise, 40 lower, 20 damping firmer, 10 damping softer
      last006Len = len > 8 ? 8 : len;
      memcpy(last006, d, last006Len);
      last006Time = millis();
      break;

    case 0x00A:  // Alarm: bytes 5-6 = 00 00 off, 02 80 armed (locked from outside), 06 A0 armed + bus going to sleep
      if (len >= 7) car.alarmArmed = (d[5] | d[6]) != 0;
      break;

    case 0x007:  // Central locking status: byte 2 = DOOR_* bits, 1 = unlocked; 0x80 = locks moving
      if (len >= 3) car.locks = d[2];
      break;

    case 0x114:  // Driver's seat heat level (every 500 ms). Button is 0x210.
      if (len >= 1) car.driverSeatHeat = seatHeatLevel(d[0]);
      break;

    case 0x115:  // Passenger seat heat level (every 500 ms). Button is 0x211.
      if (len >= 1) car.passengerSeatHeat = seatHeatLevel(d[0]);
      break;

    // 0x304 byte 0 bit 0x80 is NOT the door: it follows easy entry (steering
    // column moved out). Cleared by key in, set by door open, unchanged on door
    // shut, and silent when easy entry is switched off.

    case 0x328:  // Head unit -> cluster text (see README "0x328"): A0 = open channel (numbering restarts at 0),
                 // 2n / 1n = text pieces. Not decoded, only watched so our own text doesn't collide with it.
      if (len >= 1) {
        if (d[0] == 0xA0) dashNextSeq = 0;
        uint8_t type = d[0] >> 4;
        if (type == 0x2 || type == 0x1) {
          dashHeadUnitTime = millis();
          if (dashPieceIsFirst && len >= 2 && (d[1] == 0x61 || d[1] == 0x62)) dashHeadUnitNavWrite = true;
          dashPieceIsFirst = type == 0x1;  // after a last piece (1n) the next piece starts a new message
        } else {
          dashPieceIsFirst = true;         // channel frames (Ax) sit between messages
        }
      }
      break;


    case 0x262:  // Cluster -> head unit: Bn = "got it, next I want piece n";
                 // AF 01 <page> <buttons> = steering-wheel buttons with the page showing (README "0x330")
      if (len >= 1 && (d[0] >> 4) == 0xB) {
        dashNextSeq = d[0] & 0x0F;
        dashLastAck = d[0];
        dashLastAckTime = millis();
      }
      if (len >= 4 && d[0] == 0xAF) {
        uint8_t pressed = d[3] & ~dashAfButtons;
        dashAfButtons = d[3];
        if (pressed) {
          dashWheelPresses |= pressed;
          dashWheelPressPage = d[2];
        }
      }
      break;

    // Add new messages here.
  }
}

// ===================================================================
// SENDING: send a few frames on request (from BLE), with safety limits.
// The controller starts listen-only and switches to normal mode for the first send.
// It then stays in normal mode while the car's bus is awake (no driver restarts = no lost frames),
// and goes back to listen-only when the bus goes quiet or the controller hits bus-off.
// ===================================================================
static bool canStartDriver(twai_mode_t mode);
static void canReceiveAll();
static bool normalMode = false;        // the controller is in normal mode (acks frames, can send)
static uint32_t txFailedBase = 0, busErrBase = 0;  // driver counters at the start of a send, for "DONE ..."

struct SendRequest {
  uint32_t id;
  int count;                                // number of frames
  uint8_t len[CAN_SEND_MAX_FRAMES];
  uint8_t data[CAN_SEND_MAX_FRAMES][8];
  uint16_t gapMs[CAN_SEND_MAX_FRAMES];      // wait after this frame before the next one
};
static SendRequest sendReq;                 // filled by the BLE task
static volatile bool sendReqReady = false;  // true = sendReq waiting for canSendStep
static SendRequest sendJob;                 // the send that is running
// IDLE = nothing sending. SENDING = a frame list. MOVING = a button held from the app.
// RELEASING = sending the "button released" frames. LINGER = short pause after a send (CAN_SEND_HOLD_MS), then IDLE.
// LOCK_WAIT = in normal mode, waiting for the panel's next 0x006 so the copy goes in right after it.
// SEND_WAKING = sending a short burst to wake a sleeping bus, then waiting for real traffic before the command runs.
// DASH_ACK = our dash text went out, waiting for the cluster's Bn ack.
static enum { SEND_IDLE, SEND_SENDING, SEND_MOVING, SEND_RELEASING, SEND_LOCK_WAIT, SEND_WAKING, SEND_DASH_ACK, SEND_LINGER } sendState = SEND_IDLE;
static int sendNext = 0;                    // next frame of sendJob
static int sendOk = 0, sendFailed = 0;
static unsigned long sendNextAt = 0;        // when to send the next frame / leave normal mode
static unsigned long sendLastStart = 0;
static void (*sendStatusHandler)(const char *text) = nullptr;
static void (*dashStatusHandler)(const char *text) = nullptr;
static bool dashStatusActive = false;  // true while a dash text runs: its results go to dashStatusHandler

void canSetSendStatusHandler(void (*handler)(const char *text)) { sendStatusHandler = handler; }
void canSetDashStatusHandler(void (*handler)(const char *text)) { dashStatusHandler = handler; }

// Press-and-hold (seat movement, windows). The BLE task writes these, canSendStep reads them.
// The app repeats its write while the finger is down; if the writes stop for
// CAN_HOLD_TIMEOUT_MS (finger up, phone gone, app crashed), the seat stops.
static portMUX_TYPE holdLock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t holdReqId = 0;
static uint8_t holdReqBits = 0;             // 0 = stop
static unsigned long holdReqTime = 0;       // time of the last write
static uint32_t holdId = 0;                 // the hold that is running
static uint8_t holdBits = 0;
static uint8_t holdToggle = 0x80;           // byte 0 bit 0x80 flips on every frame, like the real switch
static unsigned long holdStart = 0;
static bool holdNeedStop = false;           // after the time limit: wait for a stop before moving again
static int releaseNext = 0;
static const char *holdStopReason = "";

// Panel buttons: a copy of the live 0x006 with one button's bit changed, like a short press
// on the panel. The panel's next frame (100 ms later) undoes it again.
struct PanelButtonInfo {
  uint8_t byteIndex;   // which byte of 0x006
  uint8_t mask;        // the button's bit
  bool activeLow;      // true = pressed clears the bit (Airmatic, byte 2); false = pressed sets it (byte 0)
  const char *name;    // status text while sending
};
static const PanelButtonInfo panelButtons[] = {  // index = PanelButton
  {0, 0x00, false, ""},
  {0, 0x80, false, "LOCKING"},
  {0, 0x40, false, "UNLOCKING"},
  {0, 0x20, false, "SUNSHADE UP"},
  {0, 0x10, false, "SUNSHADE DOWN"},
  {0, 0x08, false, "HEADRESTS"},
  {2, 0x80, true,  "AIRMATIC RAISE"},
  {2, 0x40, true,  "AIRMATIC LOWER"},
  {2, 0x20, true,  "DAMPING FIRMER"},
  {2, 0x10, true,  "DAMPING SOFTER"},
};
static_assert(sizeof(panelButtons) / sizeof(panelButtons[0]) == PANEL_BUTTON_LAST + 1, "one entry per PanelButton");
#define PANEL_BYTE0_BUTTONS 0xF8  // every known button bit in byte 0 (released = 0)
#define PANEL_BYTE2_BUTTONS 0xF0  // every known button bit in byte 2 (released = 1)
static volatile uint8_t panelReq = 0;       // 0 = none, else a PanelButton (set by the BLE task)
static volatile uint8_t flashReq = 0;       // 0 = none, else number of turn-signal flashes (set by the BLE task)
static uint8_t panelButton = 0;
static unsigned long lockWaitStart = 0;

// Dash text test (canDashText): one message on the cluster's text channel
static uint8_t dashReqData[CAN_DASH_MAX_BYTES];   // address, format bytes, text, 00 (filled by the BLE task)
static int dashReqLen = 0;
static volatile bool dashReqReady = false;
static unsigned long dashReqTime = 0;             // when it was queued (gives up if the head unit stays busy)
static bool dashJob = false;                      // the running sendJob is dash text: wait for an ack afterwards
static uint8_t dashWantAck = 0;                   // the Bn we expect back
static unsigned long dashAckWaitStart = 0;
static bool dashFromMenu = false;                 // queued by the menu (canDashWrite): results only go to Serial
static bool dashFromMenuRunning = false;
static volatile int8_t dashMenuResult = 1;        // the menu's last write: 0 = still going, 1 = acked ok, -1 = failed
static unsigned long dashTestUntil = 0;           // the menu leaves the dash alone until then after a test text

// Bus wake: a command may wake a sleeping bus by transmitting a few frames (see CAN_WAKE_* in config.h).
static int wakeFrameN = 0;
static unsigned long wakeStart = 0;

static void sendStatus(const char *text) {
  Serial.printf("CAN send: %s\n", text);
  if (dashFromMenuRunning) {  // the menu's own writes: only problems go to the app, not every update
    if (dashStatusHandler && (DASH_MENU_DEBUG || text[0] == 'E')) {
      char t[80];
      snprintf(t, sizeof(t), "MENU %s", text);
      dashStatusHandler(t);
    }
    return;
  }
  if (dashStatusActive) { if (dashStatusHandler) dashStatusHandler(text); }
  else if (sendStatusHandler) sendStatusHandler(text);
}

static bool sendIdAllowed(uint32_t id) {
  static const uint32_t allowed[] = CAN_SEND_ALLOWED_IDS;
  for (uint32_t a : allowed) if (a == id) return true;
  return false;
}

static int hexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Parses the send text into r. Returns nullptr if fine, else the error text.
//   "210#800020,000020"           frames separated by commas
//   "210#810000/010000*12,800000" a group (frames joined by /) repeated 12 times,
//                                 here: 24 frames, then 1 more
static const char *parseSend(const char *text, SendRequest &r) {
  const char *p = text;
  while (*p == ' ') p++;
  char *end;
  r.id = strtoul(p, &end, 16);
  if (end == p || *end != '#') return "ERR format: use ID#DATA,DATA";
  if (r.id > 0x7FF) return "ERR ID too big";
  p = end + 1;
  r.count = 0;
  while (true) {
    // One group: hex frames joined by '/'
    int groupStart = r.count;
    while (true) {
      if (r.count >= CAN_SEND_MAX_FRAMES) return "ERR too many frames";
      int n = 0;
      while (true) {
        int hi = hexDigit(p[0]);
        if (hi < 0) break;
        int lo = hexDigit(p[1]);
        if (lo < 0) return "ERR odd number of hex digits";
        if (n >= 8) return "ERR more than 8 bytes";
        r.data[r.count][n++] = (hi << 4) | lo;
        p += 2;
      }
      r.gapMs[r.count] = CAN_SEND_GAP_MS;
      r.len[r.count++] = n;
      if (*p == '/') { p++; continue; }
      break;
    }
    // Optional "*N": the group N times in total
    if (*p == '*') {
      long times = strtol(p + 1, &end, 10);
      if (end == p + 1 || times < 1) return "ERR bad repeat count";
      p = end;
      int groupLen = r.count - groupStart;
      if (r.count + (times - 1) * groupLen > CAN_SEND_MAX_FRAMES) return "ERR too many frames";
      for (long t = 1; t < times; t++) {
        for (int i = 0; i < groupLen; i++) {
          r.len[r.count] = r.len[groupStart + i];
          r.gapMs[r.count] = r.gapMs[groupStart + i];
          memcpy(r.data[r.count], r.data[groupStart + i], 8);
          r.count++;
        }
      }
    }
    while (*p == ' ') p++;
    if (*p == ',') { p++; continue; }
    if (*p == '\0' || *p == '\r' || *p == '\n') return nullptr;
    return "ERR bad character";
  }
}

// Called from the BLE task. Checks the request and hands it to canSendStep.
const char *canRequestSend(const char *text) {
  if (!CAN_WRITE_ENABLED) return "ERR sending disabled (CAN_WRITE_ENABLED)";
  if (sendReqReady || sendState != SEND_IDLE) return "ERR busy";
  static SendRequest r;  // static: too big for the BLE task's stack
  const char *err = parseSend(text, r);
  if (err) return err;
  if (!sendIdAllowed(r.id)) return "ERR ID not allowed";
  sendReq = r;
  sendReqReady = true;
  return "QUEUED";
}

// Called from the BLE task: seat 0 = driver, 1 = passenger; dir 0 = stop, 1 = forward, 2 = backward.
// Call it again every ~100 ms while the button is held.
const char *canSeatMove(uint8_t seat, uint8_t dir) {
  if (!CAN_WRITE_ENABLED) return "ERR sending disabled (CAN_WRITE_ENABLED)";
  static const uint8_t dirBits[] = {0x00, 0x01, 0x02};  // 0x210/0x211 byte 0 bits
  if (seat > 1) return "ERR seat must be 0 or 1";
  if (dir > 2) return "ERR dir must be 0, 1 or 2";
  portENTER_CRITICAL(&holdLock);
  holdReqId = seat == 0 ? 0x210 : 0x211;
  holdReqBits = dirBits[dir];
  holdReqTime = millis();
  portEXIT_CRITICAL(&holdLock);
  return dir == 0 ? "STOP" : "OK";
}

// Window moves, for the app and the dash menu alike (see can_bus.h). Every move is automatic: the board keeps
// "holding the button" until no window position has changed for 1.5 s (they're at the end), or the hold time limit.
// Commands, same layout (08 active, 04 up, + one bit per window: 10 driver, 20 passenger, 40 / 80 rears):
//   key out: 0x042 + 0x041 (key's infrared at the passenger / driver handle): 08 down / 0C up.
//            A door ignores the one it sends itself, so both go out: driver's door obeys 0x042, passenger's 0x041.
//   key in:  0x250 (climate panel): 08 down (plain), 0D up (the climate's close-all, which also saves the positions),
//            F9 = reopen all to the positions the last close-all saved.
static bool winJob = false;
static unsigned long winJobStart = 0, winJobLastMove = 0;
static uint8_t winJobPos[4];

const char *canWindowMove(uint8_t window, uint8_t dir) {
  if (!CAN_WRITE_ENABLED) return "ERR sending disabled (CAN_WRITE_ENABLED)";
  static const uint8_t windowBits[] = {0x10, 0x20, 0x40, 0x80, 0xF0};
  if (window > 4) return "ERR window must be 0-4";
  if (dir > 4) return "ERR dir must be 0-4";
  if (dir == 0) return "OK";  // the app's button release: the move carries on by itself (stop = 4)
  portENTER_CRITICAL(&holdLock);
  if (dir == 4) {
    if (winJob) { winJob = false; holdReqBits = 0; holdReqTime = millis(); }
    portEXIT_CRITICAL(&holdLock);
    return "STOP";
  }
  bool keyIn = car.keyInserted;
  uint32_t id = (keyIn || dir == 3) ? 0x250 : 0x042;
  uint8_t bits = dir == 3 ? 0xF9 : (windowBits[window] | 0x08 | (dir == 2 ? (keyIn ? 0x05 : 0x04) : 0x00));
  if (!(winJob && holdReqId == id && holdReqBits == bits)) {  // the app repeats its write while held: don't restart
    winJob = true;
    winJobStart = winJobLastMove = millis();
    memcpy(winJobPos, car.windowOpen, 4);
    holdReqId = id;
    holdReqBits = bits;
  }
  holdReqTime = millis();
  portEXIT_CRITICAL(&holdLock);
  return "OK";
}

bool canWindowBusy() { return winJob; }

// CAN task: keeps a window move "held" until the windows stop
static void windowJobStep(unsigned long now) {
  if (!winJob) return;
  if (memcmp(winJobPos, car.windowOpen, 4) != 0) { memcpy(winJobPos, car.windowOpen, 4); winJobLastMove = now; }
  bool done = (now - winJobStart > 1500 && now - winJobLastMove > 1500) || now - winJobStart > CAN_HOLD_MAX_MS - 500;
  portENTER_CRITICAL(&holdLock);
  if (!winJob) {}                                                          // stopped meanwhile
  else if (holdReqId != 0x250 && holdReqId != 0x042) winJob = false;       // a seat move (or a disconnect's stop) took over
  else if (done) { winJob = false; holdReqBits = 0; holdReqTime = now; }
  else holdReqTime = now;                                                  // keep "holding the button"
  portEXIT_CRITICAL(&holdLock);
}

// singleShot = try once (button frames, which are sent several times anyway);
// false = the controller retries by itself if another frame wins the bus (dash text, where every piece must arrive)
static bool sendFrame(uint32_t id, const uint8_t *data, int len, bool singleShot = true) {
  twai_message_t m = {};
  m.identifier = id;
  m.data_length_code = len;
  m.flags = singleShot ? TWAI_MSG_FLAG_SS : TWAI_MSG_FLAG_NONE;
  memcpy(m.data, data, len);
  bool ok = twai_transmit(&m, 0) == ESP_OK;
  if (ok) sendOk++;
  else sendFailed++;
  return ok;
}

// Called from the BLE task: one short press of a panel button (PanelButton in can_bus.h).
const char *canPanelButton(uint8_t button) {
  if (!CAN_WRITE_ENABLED) return "ERR sending disabled (CAN_WRITE_ENABLED)";
  if (button < 1 || button > PANEL_BUTTON_LAST) return "ERR unknown button";
  if (panelReq != 0 || flashReq != 0) return "ERR busy";  // waits for a running send (e.g. a dash update) to finish
  panelReq = button;
  return "QUEUED";
}

// Called from the BLE task: flash the turn signals 1-3 times, like the lock module's
// lock/unlock confirmation on 0x005. Refused while the engine runs (no fake signals while driving).

const char *canFlashSignals(uint8_t count) {
  if (!CAN_WRITE_ENABLED) return "ERR sending disabled (CAN_WRITE_ENABLED)";
  if (count < 1 || count > 3) return "ERR flashes must be 1-3";
  if (car.engineRunning) return "ERR not while the engine runs";
  if (flashReq != 0 || panelReq != 0) return "ERR busy";  // waits for a running send to finish
  flashReq = count;
  return "QUEUED";
}

// Builds the 0x005 frames for `count` flashes, timed like capture 6:
// "03 23" for ~690 ms (repeated every 100 ms in case the light module wants it refreshed), then "00 00",
// and the next flash starts ~30 ms later.
static void buildFlashJob(uint8_t count) {
  sendJob.id = 0x005;
  sendJob.count = 0;
  for (int f = 0; f < count; f++) {
    for (int i = 0; i < CAN_FLASH_ON_FRAMES; i++) {
      int n = sendJob.count++;
      sendJob.len[n] = 2;
      sendJob.data[n][0] = 0x03; sendJob.data[n][1] = 0x23;
      sendJob.gapMs[n] = i == CAN_FLASH_ON_FRAMES - 1 ? CAN_FLASH_ON_MS - (CAN_FLASH_ON_FRAMES - 1) * 100 : 100;
    }
    int n = sendJob.count++;
    sendJob.len[n] = 2;
    sendJob.data[n][0] = 0x00; sendJob.data[n][1] = 0x00;
    sendJob.gapMs[n] = CAN_FLASH_OFF_MS;
  }
  // One more "00 00": frames are single-shot, so make sure "off" gets through
  int n = sendJob.count++;
  sendJob.len[n] = 2;
  sendJob.data[n][0] = 0x00; sendJob.data[n][1] = 0x00;
  sendJob.gapMs[n] = CAN_SEND_GAP_MS;
}

const char *canLockDoors(bool lock) { return canPanelButton(lock ? PANEL_LOCK : PANEL_UNLOCK); }

// Like a quick turn of the key in the driver's door lock: 0x041 = 02 (lock) / 01 (unlock) for 200 ms, then 00.
// The real key arms / disarms the alarm this way (unlike the interior button). Short on purpose:
// held past ~0.8 s, the key also starts closing / opening the windows.
const char *canKeyLock(bool lock) {
  if (!CAN_WRITE_ENABLED) return "ERR sending disabled (CAN_WRITE_ENABLED)";
  if (sendReqReady || sendState != SEND_IDLE) return "ERR busy";
  static SendRequest r;
  r.id = 0x041;
  r.count = 6;
  for (int i = 0; i < r.count; i++) {
    r.len[i] = 1;
    r.data[i][0] = i < 5 ? (lock ? 0x02 : 0x01) : 0x00;
    r.gapMs[i] = CAN_SEND_GAP_MS;
  }
  sendReq = r;
  sendReqReady = true;
  return "QUEUED";
}

// Called from the BLE task: "62/110100000000/HELLO" = address / format bytes (hex, may be empty) / text.
// \xx in the text = one raw byte in hex (e.g. \B0), for trying special characters.
const char *canDashText(const char *text) {
  if (!CAN_WRITE_ENABLED) return "ERR sending disabled (CAN_WRITE_ENABLED)";
  if (dashReqReady || sendState != SEND_IDLE) return "ERR busy (menu or a button is sending), try again";
  const char *p = text;
  while (*p == ' ') p++;
  static uint8_t buf[CAN_DASH_MAX_BYTES];
  int n = 0;
  // Address and format bytes: hex pairs, each part ended by '/'
  for (int part = 0; part < 2; part++) {
    while (*p != '/') {
      if (*p == ' ') { p++; continue; }
      int hi = hexDigit(p[0]), lo = hexDigit(p[1]);
      if (hi < 0 || lo < 0) return "ERR format: addr/format/text, e.g. 62/110100000000/HELLO";
      if (n >= CAN_DASH_MAX_BYTES - 1) return "ERR text too long";
      buf[n++] = (hi << 4) | lo;
      p += 2;
    }
    if (part == 0 && n != 1) return "ERR address must be one byte, e.g. 62";
    p++;  // skip '/'
  }
  // Text, with \xx escapes
  while (*p && *p != '\r' && *p != '\n') {
    uint8_t c = (uint8_t)*p++;
    if (c == '\\') {
      int hi = hexDigit(p[0]), lo = hexDigit(hi < 0 ? 0 : p[1]);
      if (hi < 0 || lo < 0) return "ERR \\ needs two hex digits";
      c = (hi << 4) | lo;
      p += 2;
    }
    if (n >= CAN_DASH_MAX_BYTES - 1) return "ERR text too long";
    buf[n++] = c;
  }
  buf[n++] = 0x00;  // end of text
  memcpy(dashReqData, buf, n);
  dashReqLen = n;
  dashReqTime = millis();
  dashFromMenu = false;
  dashTestUntil = millis() + CAN_DASH_TEST_HOLD_MS;  // keep the menu from drawing over the test
  dashHeadUnitNavWrite = true;  // the menu's text is gone now: it draws both lines again once the hold ends
  dashReqReady = true;
  return "QUEUED";
}

// For the dash menu: queue one message = address, prefix bytes (e.g. 11 01 00 00 00 00), text, 00.
bool canDashWrite(uint8_t addr, const uint8_t *prefix, int prefixLen, const char *text) {
  if (!canDashReady()) return false;
  int n = 0;
  dashReqData[n++] = addr;
  for (int i = 0; i < prefixLen && n < CAN_DASH_MAX_BYTES - 1; i++) dashReqData[n++] = prefix[i];
  for (const char *p = text; *p && n < CAN_DASH_MAX_BYTES - 1; p++) dashReqData[n++] = (uint8_t)*p;
  dashReqData[n++] = 0x00;
  dashReqLen = n;
  dashReqTime = millis();
  dashFromMenu = true;
  dashMenuResult = 0;
  dashReqReady = true;
  return true;
}

int canDashWriteResult() { return dashMenuResult; }

// True when a menu write can be queued right now
bool canDashReady() {
  return CAN_WRITE_ENABLED && !dashReqReady && sendState == SEND_IDLE && car.canDataFresh()
      && (long)(millis() - dashTestUntil) >= 0;
}


uint8_t canTakeWheelPresses(uint8_t *page) {
  uint8_t p = dashWheelPresses;
  dashWheelPresses = 0;
  if (page) *page = dashWheelPressPage;
  return p;
}

// A button only counts as held while both the wheel module (0x330) and the cluster (0x262 AF) say so,
// so one missed release frame can't make the menu think it's held forever
uint8_t canWheelHeld() { return dashAfButtons; }

bool canTakeHeadUnitNavWrite() {
  bool w = dashHeadUnitNavWrite;
  dashHeadUnitNavWrite = false;
  return w;
}

// Splits the dash message into 0x328 pieces, numbered from the number the cluster wants next:
// 2n = more follows, 1n = last piece. Always 8 bytes; after the end the rest of the last piece
// keeps the previous piece's bytes, like the head unit does.
static void buildDashJob() {
  sendJob.id = 0x328;
  sendJob.count = 0;
  uint8_t seq = dashNextSeq;
  uint8_t f[8] = {0};
  for (int i = 0; i < dashReqLen; i += 7) {
    bool last = i + 7 >= dashReqLen;
    f[0] = (last ? 0x10 : 0x20) | seq;
    for (int k = 0; k < 7 && i + k < dashReqLen; k++) f[1 + k] = dashReqData[i + k];
    int c = sendJob.count++;
    memcpy(sendJob.data[c], f, 8);
    sendJob.len[c] = 8;
    sendJob.gapMs[c] = CAN_DASH_FRAME_GAP_MS;
    seq = (seq + 1) & 0x0F;
  }
  dashWantAck = 0xB0 | seq;
}

// Leaves listen-only mode. Never wakes a sleeping car.
static bool enterNormalMode() {
  if (!car.canDataFresh()) { sendStatus("ERR bus asleep, nothing sent"); return false; }
  if (!normalMode && !canStartDriver(TWAI_MODE_NORMAL)) {
    canStartDriver(TWAI_MODE_LISTEN_ONLY);
    sendStatus("ERR could not enter normal mode");
    return false;
  }
  twai_status_info_t s;
  twai_get_status_info(&s);
  txFailedBase = s.tx_failed_count;
  busErrBase = s.bus_error_count;
  sendOk = sendFailed = 0;
  return true;
}

// Runs in the main loop (from canPoll): one step of the running send.
static void canSendStep() {
  if (!CAN_WRITE_ENABLED) return;
  unsigned long now = millis();

  windowJobStep(now);

  // What the app wants right now
  portENTER_CRITICAL(&holdLock);
  uint32_t reqId = holdReqId;
  uint8_t reqBits = holdReqBits;
  unsigned long reqTime = holdReqTime;
  portEXIT_CRITICAL(&holdLock);
  bool holdFresh = reqBits != 0 && (long)(now - reqTime) < CAN_HOLD_TIMEOUT_MS;  // signed: reqTime may be a hair newer than now
  if (reqBits == 0) holdNeedStop = false;  // the app sent a stop: moving is allowed again
  bool holdWanted = holdFresh && !holdNeedStop;

  // Wake a sleeping bus first, if a command wants to run and the bus is quiet
  bool wantCommand = holdWanted || sendReqReady || panelReq != 0 || flashReq != 0;
  if (sendState == SEND_IDLE && wantCommand && CAN_WAKE_ENABLED && !car.canDataFresh()) {
    digitalWrite(CAN_STB_PIN, HIGH);  // make sure the TJA1055 is in normal mode (STB=EN=HIGH)
    digitalWrite(CAN_EN_PIN, HIGH);
    if (!canStartDriver(TWAI_MODE_NORMAL)) {
      canStartDriver(TWAI_MODE_LISTEN_ONLY);
      sendStatus("ERR could not enter normal mode");
      holdNeedStop = true; panelReq = 0; flashReq = 0; sendReqReady = false;
      return;
    }
    sendOk = sendFailed = 0;
    wakeFrameN = 0;
    wakeStart = now;
    sendNextAt = now;
    sendState = SEND_WAKING;
    sendStatus("WAKING");
  }

  if (sendState == SEND_WAKING) {
    if (car.canDataFresh()) {                 // the bus answered: real frames are coming in
      sendState = SEND_IDLE;                  // the command runs on the next tick (already in normal mode)
      sendStatus("AWAKE");
      return;
    }
    if (now - wakeStart > CAN_WAKE_TIMEOUT_MS) {
      canStartDriver(TWAI_MODE_LISTEN_ONLY);
      sendState = SEND_IDLE;
      holdNeedStop = true; panelReq = 0; flashReq = 0; sendReqReady = false;  // don't loop forever on a dead bus
      sendStatus("ERR wake failed, bus asleep");
      return;
    }
    if (wakeFrameN < CAN_WAKE_FRAMES && (long)(now - sendNextAt) >= 0) {
      uint8_t d[1] = {0x00};  // 0x00 -> long dominant run, so the transceiver wake filter trips
      sendFrame(CAN_WAKE_ID, d, 1);
      wakeFrameN++;
      sendNextAt = now + CAN_SEND_GAP_MS;
    }
    return;  // stay here until the bus wakes or we time out
  }

  // Start a hold (also straight from LINGER, still in normal mode)
  if ((sendState == SEND_IDLE || sendState == SEND_LINGER) && holdWanted) {
    if (sendState == SEND_IDLE && !enterNormalMode()) {
      holdNeedStop = true;  // don't retry on every loop; the next stop + press tries again
      return;
    }
    holdId = reqId;
    holdBits = reqBits;
    holdToggle = 0x80;
    holdStart = now;
    sendNextAt = now;
    sendState = SEND_MOVING;
    sendStatus("MOVING");
  }

  // Start a panel button press
  if (sendState == SEND_IDLE && panelReq != 0) {
    panelButton = panelReq;
    panelReq = 0;
    if (sendLastStart != 0 && now - sendLastStart < CAN_SEND_MIN_GAP_MS) {
      sendStatus("ERR too soon, wait a second");
      return;
    }
    // enterNormalMode refuses a sleeping bus; once awake, SEND_LOCK_WAIT waits for the panel's next 0x006
    if (!enterNormalMode()) return;
    sendLastStart = now;
    lockWaitStart = now;
    sendState = SEND_LOCK_WAIT;
  }

  // Wait for the panel's next 0x006, then send our copy(s) just after it, before the one after that
  if (sendState == SEND_LOCK_WAIT) {
    const PanelButtonInfo &b = panelButtons[panelButton];
    if ((long)(last006Time - lockWaitStart) > 0 && last006Len <= b.byteIndex) {
      sendNextAt = now;
      sendState = SEND_LINGER;
      sendStatus("ERR 0x006 too short for this button");
    } else if ((long)(last006Time - lockWaitStart) > 0) {
      uint8_t frame[8];
      memcpy(frame, last006, 8);
      // Release every known button (in case the copy caught a real press), then press ours
      frame[0] &= ~PANEL_BYTE0_BUTTONS;
      if (last006Len > 2) frame[2] |= PANEL_BYTE2_BUTTONS;
      if (b.activeLow) frame[b.byteIndex] &= ~b.mask;
      else             frame[b.byteIndex] |= b.mask;
      sendJob.id = 0x006;
      sendJob.count = CAN_LOCK_FRAMES;
      for (int i = 0; i < CAN_LOCK_FRAMES; i++) {
        sendJob.len[i] = last006Len;
        sendJob.gapMs[i] = CAN_SEND_GAP_MS;
        memcpy(sendJob.data[i], frame, 8);
      }
      sendNext = 0;
      sendNextAt = now + 10;
      sendState = SEND_SENDING;
      sendStatus(b.name);
    } else if (now - lockWaitStart > 300) {
      sendNextAt = now;
      sendState = SEND_LINGER;
      sendStatus("ERR 0x006 stopped coming");
    }
  }

  // Start a turn-signal flash
  if (sendState == SEND_IDLE && flashReq != 0) {
    uint8_t count = flashReq;
    flashReq = 0;
    if (sendLastStart != 0 && now - sendLastStart < CAN_SEND_MIN_GAP_MS) {
      sendStatus("ERR too soon, wait a second");
      return;
    }
    if (car.engineRunning) { sendStatus("ERR not while the engine runs"); return; }
    if (!enterNormalMode()) return;
    sendLastStart = now;
    buildFlashJob(count);
    sendNext = 0;
    sendNextAt = now;
    sendState = SEND_SENDING;
    sendStatus(count == 1 ? "FLASHING 1" : count == 2 ? "FLASHING 2" : "FLASHING 3");
  }

  // Start a frame list
  if (sendState == SEND_IDLE && sendReqReady) {
    sendJob = sendReq;
    sendReqReady = false;
    if (sendLastStart != 0 && now - sendLastStart < CAN_SEND_MIN_GAP_MS) {
      sendStatus("ERR too soon, wait a second");
      return;
    }
    if (!enterNormalMode()) return;
    sendLastStart = now;
    sendNext = 0;
    sendNextAt = now;
    sendState = SEND_SENDING;
  }

  // Start a dash text, once the head unit isn't in the middle of its own message.
  // Buttons and seats go first: dash text waits while any of them is pending.
  // Dash text doesn't use or set sendLastStart, so menu updates never make a button press "too soon".
  bool otherPending = holdWanted || sendReqReady || panelReq != 0 || flashReq != 0;
  if (sendState == SEND_IDLE && dashReqReady && !otherPending) {
    bool busy = now - dashHeadUnitTime < CAN_DASH_QUIET_MS;
    if (busy && now - dashReqTime <= CAN_DASH_WAIT_MS) return;  // head unit mid-message: try again on a later loop
    dashReqReady = false;
    dashFromMenuRunning = dashFromMenu;
    dashStatusActive = !dashFromMenu;  // a test text's results go to the dash characteristic
    if (busy) {
      sendStatus("ERR head unit kept sending, nothing sent");
      if (dashFromMenu) dashMenuResult = -1;
      dashStatusActive = dashFromMenuRunning = false;
    } else {
      // Numbering unknown (we missed the head unit's A0, e.g. the board restarted while the car was on):
      // send with our best guess anyway. The cluster's Bn answer tells us the right number and we resend.
      if (!enterNormalMode()) {
        if (dashFromMenu) dashMenuResult = -1;
        dashStatusActive = dashFromMenuRunning = false;
        return;
      }
      buildDashJob();
      dashJob = true;
      sendNext = 0;
      sendNextAt = now;
      sendState = SEND_SENDING;
      // e.g. "SENDING 62 '    UP' 3 pieces from 4": address, the readable text, pieces, first piece number
      char shown[24];
      int k = 0;
      for (int i = 1; i < dashReqLen && k < (int)sizeof(shown) - 1; i++)
        if (dashReqData[i] >= 0x20 && dashReqData[i] < 0x7F) shown[k++] = dashReqData[i];
      shown[k] = '\0';
      char text[72];
      snprintf(text, sizeof(text), "SENDING %02X '%s' %d pieces from %X", dashReqData[0], shown, sendJob.count, sendJob.data[0][0] & 0x0F);
      sendStatus(text);
    }
  }

  if (sendState == SEND_SENDING && (long)(now - sendNextAt) >= 0) {
    sendFrame(sendJob.id, sendJob.data[sendNext], sendJob.len[sendNext], !dashJob);
    sendNextAt = now + sendJob.gapMs[sendNext];
    sendNext++;
    if (sendNext >= sendJob.count && dashJob) {
      dashAckWaitStart = now;
      sendState = SEND_DASH_ACK;
    } else if (sendNext >= sendJob.count) {
      sendNextAt = now + CAN_SEND_HOLD_MS;
      sendState = SEND_LINGER;
    }
  }

  // Did the cluster take it? Its Bn should name the piece after our last one.
  // Anything else counts as failed: no resend here, the menu sends the line again shortly
  // (numbered from the ack we just got, so a wrong guess at the number fixes itself).
  if (sendState == SEND_DASH_ACK) {
    char text[48];
    bool ok = false;
    if ((long)(dashLastAckTime - dashAckWaitStart) > 0) {
      ok = dashLastAck == dashWantAck;
      if (ok) snprintf(text, sizeof(text), "ACK %02X ok", dashLastAck);
      else    snprintf(text, sizeof(text), "ERR ACK %02X, wanted %02X", dashLastAck, dashWantAck);
    } else if (now - dashAckWaitStart > CAN_DASH_ACK_TIMEOUT_MS) {
      snprintf(text, sizeof(text), "ERR no ack (wanted %02X)", dashWantAck);
    } else {
      return;  // still waiting
    }
    sendStatus(text);
    if (dashFromMenuRunning) dashMenuResult = ok ? 1 : -1;
    dashJob = false;
    sendNextAt = now + CAN_SEND_HOLD_MS;
    sendState = SEND_LINGER;
  }

  if (sendState == SEND_MOVING) {
    // Stop when the finger lifts (stop write or writes stopped), the direction changes, or time runs out
    const char *reason = nullptr;
    if (reqBits == 0) reason = "STOPPED";
    else if (!holdFresh) reason = "STOPPED app stopped sending";
    else if (reqBits != holdBits || reqId != holdId) reason = "STOPPED direction changed";
    else if (now - holdStart > CAN_HOLD_MAX_MS) { reason = "STOPPED time limit"; holdNeedStop = true; }
    if (reason) {
      holdStopReason = reason;
      releaseNext = 0;
      sendState = SEND_RELEASING;
    } else if ((long)(now - sendNextAt) >= 0) {
      if (holdId == 0x042 || holdId == 0x250) {  // window: just the bits, no toggle
        sendFrame(holdId, &holdBits, 1);
        if (holdId == 0x042) sendFrame(0x041, &holdBits, 1);  // key out: 0x042 for the driver's door, 0x041 for the passenger door
      } else {
        uint8_t d[3] = {(uint8_t)(holdToggle | holdBits), 0x00, 0x00};
        sendFrame(holdId, d, 3);
        holdToggle ^= 0x80;
      }
      sendNextAt = now + CAN_SEND_GAP_MS;
    }
  }

  // "Button released": two frames with no direction bits, like the real switch (seat: 80 00 00, 00 00 00; window: 00, 00)
  if (sendState == SEND_RELEASING && (long)(now - sendNextAt) >= 0) {
    uint8_t d[3] = {(uint8_t)(releaseNext == 0 && holdId != 0x042 && holdId != 0x250 ? 0x80 : 0x00), 0x00, 0x00};
    sendFrame(holdId, d, (holdId == 0x042 || holdId == 0x250) ? 1 : 3);
    if (holdId == 0x042) sendFrame(0x041, d, 1);
    sendNextAt = now + CAN_SEND_GAP_MS;
    if (++releaseNext >= 2) {
      sendNextAt = now + CAN_SEND_HOLD_MS;
      sendState = SEND_LINGER;
      sendStatus(holdStopReason);
    }
  }

  if (sendState == SEND_LINGER && (long)(now - sendNextAt) >= 0) {
    twai_status_info_t s;
    twai_get_status_info(&s);
    char text[64];
    // e.g. "DONE ok 4 fail 0 err 0": frames sent, frames that failed, bus errors seen
    unsigned long txFailed = s.tx_failed_count - txFailedBase;
    unsigned long failed = sendFailed + txFailed;
    snprintf(text, sizeof(text), "DONE ok %lu fail %lu err %lu",
             (unsigned long)(sendOk - txFailed), failed, (unsigned long)(s.bus_error_count - busErrBase));
    sendState = SEND_IDLE;  // stays in normal mode (see canPoll for when it goes back to listen-only)
    sendStatus(text);
    dashStatusActive = false;
    dashFromMenuRunning = false;
  }
}

void canBegin() {
  // After waking from sleep, release the pins that were held during sleep
  gpio_hold_dis((gpio_num_t)CAN_STB_PIN);
  gpio_hold_dis((gpio_num_t)CAN_EN_PIN);
  // TJA1055 Setup
  pinMode(CAN_STB_PIN, OUTPUT);
  pinMode(CAN_EN_PIN, OUTPUT);
  digitalWrite(CAN_STB_PIN, HIGH);
  digitalWrite(CAN_EN_PIN, HIGH);
  pinMode(CAN_ERR_PIN, INPUT);

  if (canStartDriver(TWAI_MODE_LISTEN_ONLY)) Serial.println("CAN: started, listen-only");
}

// (Re)starts the ESP32's CAN controller in a mode:
//   TWAI_MODE_LISTEN_ONLY = only listens, never touches the bus (the normal state)
//   TWAI_MODE_NORMAL      = acknowledges frames and can send (from the first send until the bus goes quiet)
static bool canStartDriver(twai_mode_t mode) {
  canReceiveAll();          // read what's waiting first: the restart would throw it away
  twai_stop();              // fails harmlessly if not running
  twai_driver_uninstall();  // fails harmlessly if not installed
  normalMode = false;

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, mode);
  g.rx_queue_len = 64;  // room for 64 frames waiting

  // Speed: 80 MHz / 48 / 20 = 83,333 bits per second
  twai_timing_config_t t = {};
  t.brp = 48;
  t.tseg_1 = 15;
  t.tseg_2 = 4;
  t.sjw = 3;
  t.triple_sampling = false;

  // Accept every message ID
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, &t, &f) != ESP_OK) {
    Serial.println("CAN: driver install FAILED");
    return false;
  }
  if (twai_start() != ESP_OK) {
    Serial.println("CAN: start FAILED");
    return false;
  }
  normalMode = mode == TWAI_MODE_NORMAL;
  return true;
}

// Takes every frame that's waiting. Also called just before the driver restarts (switching
// listen-only <-> normal for a send), because a restart throws away frames not yet read,
// and losing a button press or release frame makes the steering-wheel buttons unreliable.
static void canReceiveAll() {
  twai_message_t msg;
  while (twai_receive(&msg, 0) == ESP_OK) {
    canFrameCount++;
    decodeFrame(msg);
    sniffFrame(msg);
    if (canDump) {
      Serial.printf("%03lX#", (unsigned long)msg.identifier);
      for (int i = 0; i < msg.data_length_code; i++) {
        Serial.printf("%02X", msg.data[i]);
      }
      Serial.println();
    }
  }
}

void canPoll() {
  canReceiveAll();  // read first, so a send that restarts the driver below can't drop anything
  canSendStep();    // send the next queued frame, if any
  canReceiveAll();

  // Once a second, print stats
  if (millis() - canLastReport >= 1000) {
    canLastReport = millis();
    twai_status_info_t s;
    twai_get_status_info(&s);
    Serial.printf("CAN: %lu frames/s | state %d | missed %lu | bus errors %lu | ERR pin %d\n",
                  canFrameCount, (int)s.state, (unsigned long)s.rx_missed_count,
                  (unsigned long)s.bus_error_count, digitalRead(CAN_ERR_PIN));
    canFrameCount = 0;

    // Back to listen-only when the car's bus goes quiet (so we can't keep it awake) or after bus-off
    // (the controller stopped itself after too many errors; the next send starts it fresh)
    if (normalMode && sendState == SEND_IDLE && (!car.canDataFresh() || s.state == TWAI_STATE_BUS_OFF)) {
      canStartDriver(TWAI_MODE_LISTEN_ONLY);
      Serial.println(s.state == TWAI_STATE_BUS_OFF ? "CAN: bus-off, back to listen-only" : "CAN: bus quiet, back to listen-only");
    }
  }
}

void canToggleDump() {
  canDump = !canDump;
}

// True when the car's bus has gone quiet (car asleep)
bool canBusAsleep() {
  if (car.lastCanUpdate == 0) return millis() > (AWAKE_DURATION_SECONDS * 1000);  // nothing heard since waking
  return millis() - car.lastCanUpdate > 30000;                                    // was talking, now silent 30 s
}

// Stop CAN and keep the TJA1055 on, so GPIO4 can wake the board from sleep
void canPrepareForSleep() {
  panelReq = 0;
  flashReq = 0;
  dashReqReady = false;
  dashJob = false;
  dashStatusActive = false;
  dashFromMenuRunning = false;
  if (dashMenuResult == 0) dashMenuResult = -1;
  sendState = SEND_IDLE;
  sendReqReady = false;
  twai_stop();
  twai_driver_uninstall();
  normalMode = false;
  gpio_hold_en((gpio_num_t)CAN_STB_PIN);
  gpio_hold_en((gpio_num_t)CAN_EN_PIN);
  gpio_deep_sleep_hold_en();
}
