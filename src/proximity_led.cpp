#include "proximity_led.hpp"

#include <Arduino.h>

static const uint8_t TRIG_PIN = A0;
static const uint8_t ECHO_PIN = A1;
static const uint8_t PROXIMITY_LED_PIN = 13;
static const unsigned long DETECTION_DISTANCE_CM = 50;
static const unsigned long ECHO_US_PER_CM = 58;
static const unsigned long DETECTION_ECHO_US = DETECTION_DISTANCE_CM * ECHO_US_PER_CM;
static const unsigned long ECHO_TIMEOUT_US = DETECTION_ECHO_US + 2000;
static const unsigned long MEASUREMENT_INTERVAL_MS = 65;
static const unsigned long LED_ON_MS = 1000;

static unsigned long last_measurement_ms;
static unsigned long led_started_ms;
static bool led_on;
static bool target_in_range;

void setup_proximity_led(void) {
  digitalWrite(TRIG_PIN, LOW);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(PROXIMITY_LED_PIN, LOW);
  pinMode(PROXIMITY_LED_PIN, OUTPUT);

  last_measurement_ms = millis() - MEASUREMENT_INTERVAL_MS;
  led_on = false;
  target_in_range = false;
}

void update_proximity_led(void) {
  const unsigned long now = millis();
  if (led_on) {
    if (now - led_started_ms >= LED_ON_MS) {
      digitalWrite(PROXIMITY_LED_PIN, LOW);
      led_on = false;
    }
    return;
  }

  if (now - last_measurement_ms < MEASUREMENT_INTERVAL_MS) {
    return;
  }
  last_measurement_ms = now;

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  const unsigned long echo_us = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  const bool in_range = echo_us != 0 && echo_us <= DETECTION_ECHO_US;

  // Light once per approach. Wait for a clear reading before lighting again.
  if (in_range && !target_in_range) {
    digitalWrite(PROXIMITY_LED_PIN, HIGH);
    led_started_ms = millis();
    led_on = true;
  }
  target_in_range = in_range;
}
