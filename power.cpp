#include <Arduino.h>
#include <esp_sleep.h>
#include <config.h>
#include <can_bus.h>

// Puts the board in deep sleep. Wakes when CAN traffic starts, or every 5 min.
void goToSleep() {
  canPrepareForSleep();
  esp_deep_sleep_enable_gpio_wakeup(1ULL << CAN_RX_PIN, ESP_GPIO_WAKEUP_GPIO_LOW);
  esp_sleep_enable_timer_wakeup(SLEEP_DURATION_SECONDS * 1000000ULL);

  Serial.println("Car asleep: going to deep sleep");
  Serial.flush();
  esp_deep_sleep_start();
}
