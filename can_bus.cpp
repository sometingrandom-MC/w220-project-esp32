#include <Arduino.h>
#include <driver/twai.h>
#include <config.h>


unsigned long canFrameCount = 0;  // frames counted this second
unsigned long canLastReport = 0;  // time of last stats print
bool canDump = false;             // true = print every frame

void canBegin() {
  // TJA1055 listen-only mode: STB high, EN low
  pinMode(CAN_STB_PIN, OUTPUT);
  pinMode(CAN_EN_PIN, OUTPUT);
  digitalWrite(CAN_STB_PIN, HIGH);
  digitalWrite(CAN_EN_PIN, HIGH);
  pinMode(CAN_ERR_PIN, INPUT);

  // Pins + listen-only mode in the ESP32's CAN controller
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_LISTEN_ONLY);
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
    return;
  }
  if (twai_start() != ESP_OK) {
    Serial.println("CAN: start FAILED");
    return;
  }
  Serial.println("CAN: started, listen-only");
}

void canPoll() {
  // Take every frame that's waiting
  twai_message_t msg;
  while (twai_receive(&msg, 0) == ESP_OK) {
    canFrameCount++;
    if (canDump) {
      Serial.printf("%03lX#", (unsigned long)msg.identifier);
      for (int i = 0; i < msg.data_length_code; i++) {
        Serial.printf("%02X", msg.data[i]);
      }
      Serial.println();
    }
  }

  // Once a second, print stats
  if (millis() - canLastReport >= 1000) {
    canLastReport = millis();
    twai_status_info_t s;
    twai_get_status_info(&s);
    Serial.printf("CAN: %lu frames/s | state %d | missed %lu | bus errors %lu | ERR pin %d\n",
                  canFrameCount, (int)s.state, (unsigned long)s.rx_missed_count,
                  (unsigned long)s.bus_error_count, digitalRead(CAN_ERR_PIN));
    canFrameCount = 0;
  }
}

void canToggleDump() {
  canDump = !canDump;
}
