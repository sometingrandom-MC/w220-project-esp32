#pragma once
#include <Arduino.h>
#include <config.h>

//Values to define the car's states
enum KeyPosition {
  KEY_OFF = 0,        // key out, or in at position 0
  KEY_ACCESSORY = 1,  // position 1
  KEY_IGNITION = 2,   // position 2 / engine running
  KEY_CRANKING = 3    // starter turning
};

// Bits in car.doors, 1 = open. Several can be set at once.
#define DOOR_DRIVER_FRONT    0x01  // CAN 0x004 byte 0 bit 0x01
#define DOOR_PASSENGER_FRONT 0x02  // CAN 0x004 byte 0 bit 0x02
#define DOOR_DRIVER_REAR     0x04  // CAN 0x004 byte 0 bit 0x04
#define DOOR_PASSENGER_REAR  0x08  // CAN 0x004 byte 0 bit 0x08
#define DOOR_TRUNK           0x10  // CAN 0x004 byte 0 bit 0x10
#define DOOR_HOOD            0x20  // CAN 0x00E byte 0 bit 0x80
#define DOOR_BITS_FROM_004   0x1F  // the bits copied straight from 0x004 (its 0x20/0x40/0x80 are unknown)

// Bits in car.lightSwitch (CAN 0x028 byte 0, the main light switch)
#define LIGHT_SIDE       0x04  // side lamps (also set with low beam)
#define LIGHT_LOW_BEAM   0x08
#define LIGHT_FRONT_FOG  0x10  // knob pulled once
#define LIGHT_REAR_FOG   0x20  // knob pulled twice
// (the left/right parking lamp position is NOT in 0x028)

// Bits in car.interiorLights (CAN 0x014 byte 0, from the overhead control panel)
#define INTERIOR_AUTO_OFF 0x01  // door switching turned off (the auto button)
#define INTERIOR_FRONT    0x10  // front interior light on
#define INTERIOR_REAR     0x20  // rear interior light on
#define INTERIOR_READING  0x40  // a reading lamp on
#define INTERIOR_BITS     0x71

// Class that represents the physical vehicle and all of its systems
class Car {
  private:
    int _batteryAdcInput;
    int _inverterRelayOutput;
    bool _inverterState = false;
    bool _inverterAutomaticState = true;

  public:
    //Starting values for car
    KeyPosition keyPosition = KEY_OFF;
    bool keyInserted = false;
    float canBatteryVoltage = 0;
    int rpm = 0;
    bool engineRunning = false;
    float speedKmh = 0;             // CAN 0x002 bytes 0-1 / 16 (no sign: reversing reads positive too)
    uint8_t windowOpen[4] = {0xFF, 0xFF, 0xFF, 0xFF};  // % open: driver (0x010), passenger (0x011), rear 0x172, rear 0x173; 0xFF = no data yet
    char gear = '?';               // lever position, CAN 0x003 byte 1: 'P', 'R', 'N', 'D', '?' = unknown
    bool driverDoorOpen = false;
    uint8_t doors = 0;  // DOOR_* bits, 1 = open
    bool alarmArmed = true;  // CAN 0x00A bytes 5-6: 00 00 = off, 02 80 = armed, 06 A0 = armed + asleep (assumed armed until seen)
    uint8_t locks = 0xFF;  // CAN 0x007 byte 2: DOOR_* bits 0x01-0x10, 1 = unlocked; 0x80 = locks moving; 0xFF = not seen yet
    uint8_t lightSwitch = 0xFF;     // CAN 0x028 byte 0: LIGHT_* bits; 0xFF = not seen yet
    uint8_t interiorLights = 0xFF;  // CAN 0x014 byte 0 & INTERIOR_* bits; 0xFF = not seen yet
    uint8_t airmaticDamping = 0xFF; // CAN 0x003 byte 2 low digit: 0 = comfort, 1 = sport 1, 2 = sport 2; 0xFF = unknown
    uint8_t airmaticLevel = 0xFF;   // CAN 0x003 byte 2 high digit, raw (seen 7 at start, 6 after raise, 3 after lower); 0xFF = unknown
    int8_t coolantTemp = -128;      // CAN 0x002 byte 4 - 40, in C (probably coolant); -128 = engine off / no data
    uint8_t driverSeatHeat = 0;     // 0 = off, 1 = min, 2 = max
    uint8_t passengerSeatHeat = 0;  // 0 = off, 1 = min, 2 = max
    unsigned long lastCanUpdate = 0;

    // True if CAN data arrived in the last 2 s (bus awake)
    bool canDataFresh() { return millis() - lastCanUpdate < 2000; }

    Car(int batteryInput, int inverterOutput) {
      _batteryAdcInput = batteryInput;
      _inverterRelayOutput = inverterOutput;
    }

    // Initialize pins and default states
    void begin() {
      pinMode(_inverterRelayOutput, OUTPUT);
      digitalWrite(_inverterRelayOutput, LOW); // Start OFF (Active-High)
    }

    // Controls the relay state
    void setInverterState(bool turnOn) {
      if (turnOn) {
        Serial.println("System -> Inverter: ON");
        _inverterState = true;
        digitalWrite(_inverterRelayOutput, HIGH);
      } else {
        Serial.println("System -> Inverter: OFF");
        _inverterState = false;
        digitalWrite(_inverterRelayOutput, LOW);
      }
    }

    bool getInverterState() {
        return _inverterState;
    }

    // Controls if automatic mode (for the inverter) is turned on
    void setAutomaticState(bool enable) {
        if (enable) {
            Serial.println("System -> Automatic Inverter Control: ON");
        } else {
            Serial.println("System -> Automatic Inverter Control: OFF");
        }
        _inverterAutomaticState = enable;
    }

    bool getAutomaticState() {
        return _inverterAutomaticState;
    }

    // Reads the battery voltage from the ADC pin and does proper conversions.
    float getBatteryVoltage() {
      // Pin voltage in millivolts, corrected with the chip's factory calibration
      uint32_t pinMillivolts = analogReadMilliVolts(_batteryAdcInput);

      // The divider cuts the battery voltage by 5, so multiply back up
      float rawVoltage = pinMillivolts / 1000.0 * 5;
      // Then correct it with the calibration line (config.h): the raw value reads low
      float voltage = rawVoltage * BATTERY_CAL_SCALE + BATTERY_CAL_OFFSET;

      //Prints data to serial for debugging
      Serial.print("Battery Input -> Pin: ");
      Serial.print(pinMillivolts);
      Serial.print(" mV | Raw: ");
      Serial.print(rawVoltage);
      Serial.print(" V | Voltage: ");
      Serial.println(voltage);

      return voltage;
    }

};

extern Car car;
