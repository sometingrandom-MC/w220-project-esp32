#pragma once
// ESP32 Configuration
#define RELAY_PIN 18
#define BATTERY_VOLTAGE_PIN 3
#define BATTERY_CAL_SCALE 1.19588    // sensor pin calibration: real = reading x SCALE + OFFSET
#define BATTERY_CAL_OFFSET -0.838144 // (linear fit of 3 multimeter checks, 12.7-14.0 V real, Dec 13)

// Bluetooth UUID Configuration
#define BLE_NAME "Mercedes-Benz S430"
#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define AUTOMATIC_INVERTER_MODE_CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define BATTERY_VOLTAGE_CHARACTERISTIC_UUID "0859e192-00ba-4690-bb66-94d2d132a255"
#define INVERTER_STATE_CHARACTERISTIC_UUID "83a4e976-f0ac-49b7-8212-27724af75ab6"
#define CAN_BATTERY_VOLTAGE_CHARACTERISTIC_UUID "cbb15209-e8b9-4f2a-ac7d-e389eb76e38c"
#define CAN_RPM_CHARACTERISTIC_UUID "3c40635e-bb06-47cd-bb93-7f479305b1c9"
#define CAN_KEY_POSITION_CHARACTERISTIC_UUID "41437605-16c0-4ea7-91cb-9f11e7ba0d8a"
#define CAN_KEY_INSERTED_CHARACTERISTIC_UUID "8ef23772-b33e-4afb-949d-d77344cd6598"
#define CAN_ENGINE_RUNNING_CHARACTERISTIC_UUID "cd9913cd-2543-489a-9229-bc42b973ed29"
#define CAN_DRIVER_DOOR_OPEN_CHARACTERISTIC_UUID "6b70ff97-7f75-436b-bd20-729969695098"
#define CAN_SEAT_HEAT_CHARACTERISTIC_UUID "be9be02e-44c7-49a7-a236-4d356049b927" // 2 bytes: [driver, passenger], each 0 = off, 1 = min, 2 = max
#define CAN_DOORS_CHARACTERISTIC_UUID "8c4b3170-6e1a-4097-ad9e-e1f844c51d4f" // 1 byte, bits: 0x01 driver front, 0x02 passenger front, 0x04 driver rear, 0x08 passenger rear, 0x10 trunk, 0x20 hood
#define CAN_LOCKS_CHARACTERISTIC_UUID "26910710-9be3-4407-bcfc-4aa0f959b387" // 1 byte: same door bits as doors (0x01-0x10), 1 = unlocked; 0x80 = locks moving; 0xFF = no data yet
#define CAN_SNIFF_FILTER_CHARACTERISTIC_UUID "388a04a5-edf3-4c7e-b44e-f242503e66d3"
#define CAN_SEND_CHARACTERISTIC_UUID "6d8085d1-e6eb-46ea-b089-692921cc526c" // write "210#800020,000020,800020,000000" or "210#810000/010000*12,800000,000000"; read/notify gives the result
#define CAN_SEAT_MOVE_CHARACTERISTIC_UUID "713eb030-29d1-4252-a6fe-a7a1d8fe55f9" // write 2 bytes [seat 0 driver / 1 passenger, dir 0 stop / 1 forward / 2 backward] every 100 ms while held
#define CAN_WINDOW_MOVE_CHARACTERISTIC_UUID "729cbc1b-0c13-4dbc-8bf8-7a87f893234a" // write 2 bytes [window 0 driver / 1 passenger / 2 rear / 3 other rear / 4 all, dir 1 down / 2 up / 3 restore / 4 stop; 0 ignored]: automatic, runs until the windows stop
#define CAN_LOCK_COMMAND_CHARACTERISTIC_UUID "460a23e8-f522-4dc6-a2f8-73d575f7ce0e" // write 1 byte, a button on the 0x006 panel: 1 lock, 2 unlock, 3 sunshade up, 4 sunshade down, 5 rear headrests, 6 Airmatic raise, 7 Airmatic lower, 8 damping firmer, 9 damping softer; 10 flash turn signals once, 11 flash 3 times; 12 key lock (arms the alarm), 13 unlock (key unlock if the alarm is armed or unknown, else the interior unlock)
#define CAN_LIGHTS_CHARACTERISTIC_UUID "091fae6f-0690-4ad3-9aae-911102b05652" // 1 byte, light switch 0x028: 0x04 side lamps, 0x08 low beam, 0x10 front fog, 0x20 rear fog; 0xFF = no data yet
#define CAN_INTERIOR_LIGHTS_CHARACTERISTIC_UUID "1f6bd9e8-5509-4b5b-86f0-34934fe1bb04" // 1 byte, 0x014: 0x10 front, 0x20 rear, 0x40 reading lamp, 0x01 auto off; 0xFF = no data yet
#define CAN_AIRMATIC_CHARACTERISTIC_UUID "75d79aa5-caa2-445f-842a-a2c3e4f45b85" // 2 bytes [damping 0 comfort / 1 sport 1 / 2 sport 2, level raw]; 0xFF = unknown
#define CAN_COOLANT_CHARACTERISTIC_UUID "92fdb4dc-d4f5-44f4-8232-35739390345a" // 1 byte signed, C (probably coolant, 0x002 byte 4 - 40); -128 = no data
#define CAN_SPEED_CHARACTERISTIC_UUID "4a003285-4515-4da8-8b9d-33e366381c3c" // 4 bytes, float, km/h (0x002 bytes 0-1 / 16; no sign, reversing reads positive)
#define CAN_WINDOWS_CHARACTERISTIC_UUID "b6c9cced-27f6-42d4-9431-9412449fc8de" // 4 bytes, % open: [driver, passenger, rear 0x172, rear 0x173]; 0xFF = no data yet
#define CAN_GEAR_CHARACTERISTIC_UUID "67931a5a-0b2f-4338-ae06-22f5f5893336" // 1 byte, ASCII gear lever position: 'P', 'R', 'N', 'D', '?' = unknown
#define CAN_DASH_TEXT_CHARACTERISTIC_UUID "c188bfa9-4d8a-431d-aae0-73c18a5a10cf" // write "62/110100000000/HELLO" (address / format bytes hex / text, \xx = raw byte) to put text on the dash; read/notify gives the result ("ACK B3 ok", "ERR ...")
#define CAN_SNIFF_FRAMES_CHARACTERISTIC_UUID "a8cbff13-e4d6-4a82-9842-91c1e78b784d"

// Voltage Thresholds
#define INVERTER_ON_THRESHOLD 13.3
#define INVERTER_OFF_THRESHOLD 13
#define INVERTER_EMERGENCY_THRESHOLD 12.2
#define DEBUG_MODE false // Emergency threshold bypass

// Sleep Configuration
#define AWAKE_DURATION_SECONDS 2
#define SLEEP_DURATION_SECONDS 10
#define DISABLE_DEEP_SLEEP false // Debug option to disable sleep on the ESP32, for running on 5V. DO NOT RUN IN PRODUCTION

// CAN Configuration
#define CAN_WRITE_ENABLED true // master switch for sending: false = the board can never transmit
#define CAN_SEND_ALLOWED_IDS {0x210, 0x211, 0x042, 0x250} // only these IDs may be sent (seat switches: heat + movement; 0x042 window open/close; 0x250 climate window close, testing)
#define CAN_SEND_MAX_FRAMES 75     // most frames in one send request (75 x 40 ms = 3 s, the longest a seat can be moved at once)
#define CAN_SEND_GAP_MS 40         // time between frames (the real seat button uses 40 ms)
#define CAN_SEND_HOLD_MS 100       // short pause after every send before the next one may start
#define CAN_SEND_MIN_GAP_MS 1000   // shortest time between two send requests
#define CAN_HOLD_TIMEOUT_MS 400    // press-and-hold: stop if the app hasn't written for this long (it should write every 100 ms)
#define CAN_HOLD_MAX_MS 10000      // press-and-hold: stop after this long even if still held
#define CAN_LOCK_FRAMES 2          // panel buttons (lock, sunshade, Airmatic...): copies of 0x006 sent 40 ms apart, between two of the panel's own frames
#define CAN_FLASH_ON_MS 690        // turn-signal flash (0x005 "03 23"): on time per flash, from capture 6
#define CAN_FLASH_ON_FRAMES 7      // "03 23" frames per flash (every 100 ms, the last one CAN_FLASH_ON_MS - 600 before "00 00")
#define CAN_FLASH_OFF_MS 400       // "00 00" to the next flash's "03 23" (30 ms, as in capture 6, barely let the lamps go dark)
#define CAN_DASH_MAX_BYTES 63      // dash text test: most bytes in one message (address + format + text + 00 = 9 pieces)
#define CAN_DASH_FRAME_GAP_MS 30   // time between dash text pieces (the head unit uses ~30-60 ms)
#define CAN_DASH_QUIET_MS 400      // only send dash text if the head unit sent no text piece for this long
#define CAN_DASH_WAIT_MS 3000      // give up if the head unit never goes quiet within this long
#define CAN_DASH_ACK_TIMEOUT_MS 500 // the cluster acks within ~60 ms; no ack after this = it didn't take it
#define CAN_DASH_TEST_HOLD_MS 30000 // after a test text (dash text characteristic), the menu waits this long before drawing again
#define CAN_WAKE_ENABLED true      // let a command wake a sleeping bus itself, instead of refusing
#define CAN_WAKE_ID 0x7FF          // unused, lowest-priority ID sent to wake the bus; no module acts on it
#define CAN_WAKE_FRAMES 5          // wake frames to send (each is one 0x00 byte: a ~60 us dominant run; the TJA1055 wake filter needs >= 38 us)
#define CAN_WAKE_TIMEOUT_MS 800    // give up if no bus traffic appears within this long after the wake burst
// Dash menu (our pages on the dash's nav page, dash_menu.cpp)
#define DASH_MENU_ENABLED true
#define DASH_MENU_MIN_UPDATE_MS 2000     // value changes (voltage...) are written at most this often
#define DASH_MENU_SPEED_UPDATE_MS 500    // ...except on the speed and RPM pages
#define DASH_MENU_REFRESH_MS 30000       // rewrite everything this often, in case a message got lost
#define DASH_MENU_RETRY_MS 500          // a write the cluster didn't ack is tried again after this long
#define DASH_MENU_HOLD_MS 700           // holding up/down this long runs the page's action instead of flipping the page
#define DASH_MENU_HOLD_MAX_MS 10000      // a button "held" longer than this is treated as let go (a lost release frame)
#define DASH_MENU_DEBUG true            // true = every menu write's progress goes to the dash text characteristic (not just errors)
#define DASH_MENU_RESULT_MS 4000         // after answer on a button page: show SENT / BUSY / ERROR on the top right this long
#define CAN_TX_PIN 6
#define CAN_RX_PIN 4
#define CAN_ERR_PIN 1
#define CAN_STB_PIN 7
#define CAN_EN_PIN 10
#define CAN_SNIFF_MAX_IDS 64 // how many different IDs the sniffer remembers to spot changes
