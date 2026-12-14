#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <cstdint>
#include <esp_sleep.h>
#include <config.h>
#include <can_bus.h>
#include <dash_menu.h>
#include <car.h>
#include <power.h>

bool deviceConnected = false;
bool oldDeviceConnected = false;



// Instantiate with both pins
Car car(BATTERY_VOLTAGE_PIN, RELAY_PIN);

unsigned long lastReadTime = 0;
const long interval = 1000;

// Handles BLE client connections and disconnections
class ServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
      Serial.println("Client connected.");
      deviceConnected = true;
    }

    void onDisconnect(BLEServer* pServer) {
      Serial.println("Client disconnected.");
      deviceConnected = false;
      canSetSniffId(CAN_SNIFF_OFF);  // stop sniffing when the phone leaves
      canSeatMove(0, 0);             // stop any seat or window movement right away
    }
};

// Sets inverter state when the BLE characteristic is written to
class InverterStateCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      String value = pCharacteristic->getValue();
      if (value.length() > 0) {
          if (value[0] == '1') {
            car.setInverterState(true);
            car.setAutomaticState(false);
          }
          else if (value[0] == '0') {
            car.setInverterState(false);
            car.setAutomaticState(false);
          }
      }
    }
};

// Sets automatic mode's state when the BLE characteristic is written to
class InverterAutomaticCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      String value = pCharacteristic->getValue();
      if (value.length() > 0) {
          if (value[0] == '1') {
            car.setAutomaticState(true);
          }
          else if (value[0] == '0') {
            car.setAutomaticState(false);
          }
      }
    }
};

// Sets the CAN sniffer filter: "304" (an ID in hex), "ALL" or "OFF"
class CanSniffFilterCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      String value = pCharacteristic->getValue();
      value.trim();
      value.toUpperCase();
      if (value == "ALL") {
        canSetSniffId(CAN_SNIFF_ALL);
      } else if (value == "OFF" || value.length() == 0) {
        canSetSniffId(CAN_SNIFF_OFF);
      } else {
        canSetSniffId(strtoul(value.c_str(), nullptr, 16));
      }
      Serial.println("CAN sniffer -> " + value);
    }
};

// Sends CAN frames when the phone writes e.g. "210#800020,000020,800020,000000"
class CanSendCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      String value = pCharacteristic->getValue();
      value.trim();
      value.toUpperCase();
      Serial.println("CAN send request -> " + value);
      const char *status = canRequestSend(value.c_str());
      Serial.printf("CAN send: %s\n", status);
      pCharacteristic->setValue(status);
      pCharacteristic->notify();
    }
};

// Press-and-hold seat movement: the app writes [seat, dir] every ~100 ms while the button is held,
// and [seat, 0] when it's let go. If the writes stop, the board stops the seat by itself.
class CanSeatMoveCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      String value = pCharacteristic->getValue();
      if (value.length() < 2) return;
      const char *status = canSeatMove((uint8_t)value[0], (uint8_t)value[1]);
      if (status[0] == 'E') Serial.printf("Seat move: %s\n", status);  // only errors, writes come every 100 ms
    }
};

// Press-and-hold windows: same as the seats, the app writes [window, dir] every ~100 ms while held
class CanWindowMoveCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      String value = pCharacteristic->getValue();
      if (value.length() < 2) return;
      const char *status = canWindowMove((uint8_t)value[0], (uint8_t)value[1]);
      if (status[0] == 'E') Serial.printf("Window move: %s\n", status);
    }
};

void bleSendCanSendStatus(const char *text);

// Dash text test: the app writes "62/110100000000/HELLO" (address / format bytes / text), see canDashText.
// Not trimmed or upper-cased, so spaces and lower case reach the dash as typed.
class CanDashTextCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      String value = pCharacteristic->getValue();
      Serial.println("CAN dash text -> " + value);
      const char *status = canDashText(value.c_str());
      Serial.printf("CAN dash text: %s\n", status);
      pCharacteristic->setValue(status);
      pCharacteristic->notify();
    }
};

// One button on the 0x006 switch panel: the app writes 1 byte (PanelButton in can_bus.h):
// 1 lock, 2 unlock, 3 sunshade up, 4 sunshade down, 5 rear headrests,
// 6 Airmatic raise, 7 Airmatic lower, 8 damping firmer, 9 damping softer,
// 10 flash turn signals once, 11 flash 3 times (0x005, not while the engine runs)
class CanLockCommandCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      String value = pCharacteristic->getValue();
      if (value.length() < 1) return;
      uint8_t cmd = (uint8_t)value[0];
      const char *status;
      if (cmd == 10) status = canFlashSignals(1);
      else if (cmd == 11) status = canFlashSignals(3);
      else if (cmd == 12) status = canKeyLock(true);   // like the key: lock + arm the alarm
      else if (cmd == 13) {  // unlock: the key's unlock (disarms, flashes) only if the alarm is armed or unknown, else the quiet interior unlock
        bool armed = car.alarmArmed || !car.canDataFresh();
        status = armed ? canKeyLock(false) : canPanelButton(PANEL_UNLOCK);
      }
      else status = canPanelButton(cmd);
      Serial.printf("Panel button %u: %s\n", cmd, status);
      if (status[0] == 'E') bleSendCanSendStatus(status);  // errors on the send characteristic, like the rest
    }
};

// Initializes the BLE Characteristics
BLECharacteristic *pVoltageChar;
BLECharacteristic *pInverterState;
BLECharacteristic *pAutomaticInverterMode;
BLECharacteristic *pCanVoltageChar;
BLECharacteristic *pCanRPMChar;
BLECharacteristic *pCanKeyPositionChar;
BLECharacteristic *pCanKeyInsertedChar;
BLECharacteristic *pCanEngineRunningChar;
BLECharacteristic *pCanDriverDoorOpenChar;
BLECharacteristic *pCanDoorsChar;
BLECharacteristic *pCanSeatHeatChar;
BLECharacteristic *pCanLocksChar;
BLECharacteristic *pCanSniffFilterChar;
BLECharacteristic *pCanSniffFramesChar;
BLECharacteristic *pCanSendChar;
BLECharacteristic *pCanSeatMoveChar;
BLECharacteristic *pCanWindowMoveChar;
BLECharacteristic *pCanLockCommandChar;
BLECharacteristic *pCanLightsChar;
BLECharacteristic *pCanInteriorLightsChar;
BLECharacteristic *pCanAirmaticChar;
BLECharacteristic *pCanCoolantChar;
BLECharacteristic *pCanSpeedChar;
BLECharacteristic *pCanGearChar;
BLECharacteristic *pCanWindowsChar;
BLECharacteristic *pCanDashTextChar;
BLEServer *pServer;

// Called by the CAN sniffer with each changed frame, e.g. "304#80000000"
void bleSendSniffedFrame(const char *text) {
  if (!deviceConnected) return;
  pCanSniffFramesChar->setValue(text);
  pCanSniffFramesChar->notify();
}

// Called by the dash text sender with its results, e.g. "ACK B3 ok"
void bleSendCanDashStatus(const char *text) {
  pCanDashTextChar->setValue(text);
  if (deviceConnected) pCanDashTextChar->notify();
}

// Called by the CAN sender with the result, e.g. "DONE ok 4 fail 0 err 0"
void bleSendCanSendStatus(const char *text) {
  pCanSendChar->setValue(text);
  if (deviceConnected) pCanSendChar->notify();
}

void setup() {
  Serial.begin(115200);

  // Use the class to handle hardware initialization
  car.begin();
  canBegin();

  // Bluetooth Initialization
  BLEDevice::init(BLE_NAME);
  pServer = BLEDevice::createServer();

  // Assign the server callbacks here so advertising restarts on disconnect
  pServer->setCallbacks(new ServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);

  pInverterState = pService->createCharacteristic(
      INVERTER_STATE_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_WRITE
  );
  pAutomaticInverterMode = pService->createCharacteristic(
      AUTOMATIC_INVERTER_MODE_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY |BLECharacteristic::PROPERTY_WRITE
  );
  pVoltageChar = pService->createCharacteristic(
      BATTERY_VOLTAGE_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanVoltageChar = pService->createCharacteristic(
      CAN_BATTERY_VOLTAGE_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanRPMChar = pService->createCharacteristic(
      CAN_RPM_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanKeyPositionChar = pService->createCharacteristic(
      CAN_KEY_POSITION_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanKeyInsertedChar = pService->createCharacteristic(
      CAN_KEY_INSERTED_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanEngineRunningChar = pService->createCharacteristic(
      CAN_ENGINE_RUNNING_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanDriverDoorOpenChar = pService->createCharacteristic(
      CAN_DRIVER_DOOR_OPEN_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );

  pCanDoorsChar = pService->createCharacteristic(
      CAN_DOORS_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanSeatHeatChar = pService->createCharacteristic(
      CAN_SEAT_HEAT_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanLocksChar = pService->createCharacteristic(
      CAN_LOCKS_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanLightsChar = pService->createCharacteristic(
      CAN_LIGHTS_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanInteriorLightsChar = pService->createCharacteristic(
      CAN_INTERIOR_LIGHTS_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanAirmaticChar = pService->createCharacteristic(
      CAN_AIRMATIC_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanCoolantChar = pService->createCharacteristic(
      CAN_COOLANT_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanSpeedChar = pService->createCharacteristic(
      CAN_SPEED_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanGearChar = pService->createCharacteristic(
      CAN_GEAR_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanWindowsChar = pService->createCharacteristic(
      CAN_WINDOWS_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanSniffFilterChar = pService->createCharacteristic(
      CAN_SNIFF_FILTER_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE
  );
  pCanSniffFilterChar->setValue("OFF");
  pCanSniffFramesChar = pService->createCharacteristic(
      CAN_SNIFF_FRAMES_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanSniffFilterChar->setCallbacks(new CanSniffFilterCallbacks());
  pCanSendChar = pService->createCharacteristic(
      CAN_SEND_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanSendChar->setValue(CAN_WRITE_ENABLED ? "IDLE" : "DISABLED");
  pCanSendChar->setCallbacks(new CanSendCallbacks());
  canSetSendStatusHandler(bleSendCanSendStatus);
  pCanSeatMoveChar = pService->createCharacteristic(
      CAN_SEAT_MOVE_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  pCanSeatMoveChar->setCallbacks(new CanSeatMoveCallbacks());
  pCanWindowMoveChar = pService->createCharacteristic(
      CAN_WINDOW_MOVE_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  pCanWindowMoveChar->setCallbacks(new CanWindowMoveCallbacks());
  pCanLockCommandChar = pService->createCharacteristic(
      CAN_LOCK_COMMAND_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_WRITE
  );
  pCanLockCommandChar->setCallbacks(new CanLockCommandCallbacks());
  pCanDashTextChar = pService->createCharacteristic(
      CAN_DASH_TEXT_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCanDashTextChar->setValue(CAN_WRITE_ENABLED ? "IDLE" : "DISABLED");
  pCanDashTextChar->setCallbacks(new CanDashTextCallbacks());
  canSetDashStatusHandler(bleSendCanDashStatus);
  dashMenuSetChangeHandler(bleUpdateStates);  // inverter changed from the dash: tell the app
  canSetSniffHandler(bleSendSniffedFrame);

  pAutomaticInverterMode->setCallbacks(new InverterAutomaticCallbacks());
  pInverterState->setCallbacks(new InverterStateCallbacks());
  pService->start();
  BLEDevice::startAdvertising();

  Serial.println("System Ready.");
}

// Called to update states over BLE immediately after changes
void bleUpdateStates() {
    // Stop crash by preventing notify() when no client is connected
    if (!deviceConnected) return;

    // Sends inverter state
    bool inverterState = car.getInverterState();
    pInverterState->setValue((uint8_t*)&inverterState, 1);
    pInverterState->notify();

    // Sends inverter auto mode state
    bool inverterAutomaticState = car.getAutomaticState();
    pAutomaticInverterMode->setValue((uint8_t*)&inverterAutomaticState, 1);
    pAutomaticInverterMode->notify();

    //Sends CAN Battery Voltage State
    pCanVoltageChar->setValue((uint8_t*)&car.canBatteryVoltage, sizeof(car.canBatteryVoltage));
    pCanVoltageChar->notify();

    //Sends CAN RPM State
    pCanRPMChar->setValue((uint8_t*)&car.rpm, sizeof(car.rpm));
    pCanRPMChar->notify();

    //Sends CAN Key Position State (1 byte: 0=off, 1=accessory, 2=ignition, 3=cranking)
    uint8_t keyPosition = (uint8_t)car.keyPosition;
    pCanKeyPositionChar->setValue(&keyPosition, 1);
    pCanKeyPositionChar->notify();

    //Sends CAN Key Inserted State
    pCanKeyInsertedChar->setValue((uint8_t*)&car.keyInserted, 1);
    pCanKeyInsertedChar->notify();

    //Sends CAN Engine Running State
    pCanEngineRunningChar->setValue((uint8_t*)&car.engineRunning, 1);
    pCanEngineRunningChar->notify();

    //Sends CAN Driver Door Open State
    pCanDriverDoorOpenChar->setValue((uint8_t*)&car.driverDoorOpen, 1);
    pCanDriverDoorOpenChar->notify();

    //Sends CAN Doors State (1 byte, one bit per door, several can be set)
    pCanDoorsChar->setValue(&car.doors, 1);
    pCanDoorsChar->notify();

    //Sends CAN Seat Heat State (2 bytes: driver, passenger; 0 = off, 1 = min, 2 = max)
    uint8_t seatHeat[2] = {car.driverSeatHeat, car.passengerSeatHeat};
    pCanSeatHeatChar->setValue(seatHeat, 2);
    pCanSeatHeatChar->notify();

    //Sends CAN Lock State (1 byte, same bits as doors, 1 = unlocked, 0x80 = moving)
    pCanLocksChar->setValue(&car.locks, 1);
    pCanLocksChar->notify();

    //Sends light switch (1 byte, LIGHT_* bits; 0xFF = no data yet)
    pCanLightsChar->setValue(&car.lightSwitch, 1);
    pCanLightsChar->notify();

    //Sends interior lights (1 byte, INTERIOR_* bits; 0xFF = no data yet)
    pCanInteriorLightsChar->setValue(&car.interiorLights, 1);
    pCanInteriorLightsChar->notify();

    //Sends Airmatic (2 bytes: damping 0 comfort / 1 sport 1 / 2 sport 2, level raw; 0xFF = unknown)
    uint8_t airmatic[2] = {car.airmaticDamping, car.airmaticLevel};
    pCanAirmaticChar->setValue(airmatic, 2);
    pCanAirmaticChar->notify();

    //Sends coolant temperature (1 byte signed, C; -128 = no data)
    pCanCoolantChar->setValue((uint8_t*)&car.coolantTemp, 1);
    pCanCoolantChar->notify();

    //Sends speed (4 bytes, float, km/h)
    pCanSpeedChar->setValue((uint8_t*)&car.speedKmh, sizeof(car.speedKmh));
    pCanSpeedChar->notify();

    //Sends gear lever position (1 byte, 'P' / 'R' / 'N' / 'D' / '?')
    pCanGearChar->setValue((uint8_t*)&car.gear, 1);
    pCanGearChar->notify();

    //Sends window positions (4 bytes, % open: driver, passenger, rear 0x172, rear 0x173; 0xFF = no data yet)
    pCanWindowsChar->setValue(car.windowOpen, 4);
    pCanWindowsChar->notify();
}

void loop() {
    canPoll();
    dashMenuLoop();  // our pages on the dash's nav page
  // Handle BLE disconnect safely
    if (!deviceConnected && oldDeviceConnected) {
        delay(500); // Give the Bluetooth stack time to clean up
        pServer->startAdvertising();
        Serial.println("Restarting BLE advertising...");
        oldDeviceConnected = deviceConnected;
    }

  // Handle BLE connect
  if (deviceConnected && !oldDeviceConnected) {
      oldDeviceConnected = deviceConnected;
  }

  // Serial debugging controls
  if (Serial.available() > 0) {
    char incomingByte = Serial.read();
    if (incomingByte == '1') {
        car.setInverterState(true);
        car.setAutomaticState(false);
        bleUpdateStates();
    } else if (incomingByte == '0') {
        car.setInverterState(false);
        car.setAutomaticState(false);
        bleUpdateStates();
    } else if (incomingByte == '2') {
        car.setAutomaticState(true);
        bleUpdateStates();
    } else if (incomingByte == 'c') {
        canToggleDump();
    }
  }

  unsigned long currentTime = millis();
  if (currentTime - lastReadTime >= interval) {
    lastReadTime = currentTime;

    // Sends the board's own voltage reading (the sensor pin) on interval
    float pinVoltage = car.getBatteryVoltage();

    if (deviceConnected) {
        pVoltageChar->setValue((uint8_t*)&pinVoltage, sizeof(pinVoltage));
        pVoltageChar->notify();
    }

    // Voltage for the decisions below: the car's own reading on CAN while the bus is awake,
    // the sensor pin while it sleeps (the pin reads low, so CAN is preferred)
    float currentVoltage = (car.canDataFresh() && car.canBatteryVoltage > 0) ? car.canBatteryVoltage : pinVoltage;

    // Automatic inverter state control based on battery voltage and automatic mode state
    if (currentVoltage < INVERTER_OFF_THRESHOLD && car.getAutomaticState()) {
        if (car.getInverterState() != false) {
            car.setInverterState(false);
        }
    } else if (currentVoltage >= INVERTER_ON_THRESHOLD && car.getAutomaticState()) {
        if (car.getInverterState() != true) {
            car.setInverterState(true);
        }
    } else if (currentVoltage < INVERTER_EMERGENCY_THRESHOLD && !DEBUG_MODE) {
        if (car.getInverterState() != false) {
            car.setInverterState(false);
        }
    }
    // Updates connected device states
    if (deviceConnected) {
        bleUpdateStates();
    }

    // Sleep when voltage is low, the car is asleep, no phone is connected and the inverter is off
    if (currentVoltage < INVERTER_OFF_THRESHOLD && canBusAsleep() && !deviceConnected
        && !car.getInverterState() && !DISABLE_DEEP_SLEEP) {
        goToSleep();
    }
  }

  delay(10);
}
