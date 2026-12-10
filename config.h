#pragma once
// ESP32 Configuration
#define RELAY_PIN 18
#define BATTERY_VOLTAGE_PIN 3

// Bluetooth UUID Configuration
#define BLE_NAME "Mercedes-Benz S430"
#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define AUTOMATIC_INVERTER_MODE_CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define BATTERY_VOLTAGE_CHARACTERISTIC_UUID "0859e192-00ba-4690-bb66-94d2d132a255"
#define INVERTER_STATE_CHARACTERISTIC_UUID "83a4e976-f0ac-49b7-8212-27724af75ab6"

// Voltage Thresholds
#define INVERTER_ON_THRESHOLD 13.3
#define INVERTER_OFF_THRESHOLD 13
#define INVERTER_EMERGENCY_THRESHOLD 12.2
#define DEBUG_MODE false // Emergency threshold bypass

// Sleep Configuration
#define AWAKE_DURATION_SECONDS 2
#define SLEEP_DURATION_SECONDS 10
#define DISABLE_DEEP_SLEEP false // Debug option to disable sleep on the ESP32, for running on 5V

// CAN Configuration
#define CAN_WRITE_ENABLED false
#define CAN_TX_PIN 6
#define CAN_RX_PIN 4
#define CAN_ERR_PIN 1
#define CAN_STB_PIN 7
#define CAN_EN_PIN 10
