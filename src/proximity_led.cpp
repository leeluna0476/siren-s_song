#include "proximity_led.hpp"

#include <Arduino.h>
#include <util/atomic.h>

#include "servo_sweep.hpp"

static const uint8_t TRIG_PIN = A0;
static const uint8_t ECHO_PIN = A1;
static const uint8_t PROXIMITY_LED_PIN = 13;
static const uint32_t ECHO_TIMEOUT_US = 25000;
static const uint32_t LED_ON_MS = 4000;

enum echo_state_t : uint8_t { ECHO_IDLE, ECHO_WAIT_RISE, ECHO_WAIT_FALL, ECHO_READY };

static volatile echo_state_t echo_state;
static volatile uint32_t trigger_us;
static volatile uint32_t echo_rise_us;
static volatile uint16_t echo_pulse_us;
static uint32_t sample_ms;
static uint16_t sample_angle_tenths;
static uint32_t led_started_ms;
static bool led_on;

void setup_proximity_led(void) {
  digitalWrite(TRIG_PIN, LOW);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(PROXIMITY_LED_PIN, LOW);
  pinMode(PROXIMITY_LED_PIN, OUTPUT);

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    // A1 shares the port C pin-change interrupt with the instrument switches.
    PCMSK1 |= _BV(PCINT9);
    PCICR |= _BV(PCIE1);
  }
}

void start_proximity_measurement(void) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    sample_ms = millis();
    sample_angle_tenths = servo_target_angle_tenths();
    trigger_us = micros();
    echo_pulse_us = 0;
    echo_state = (PINC & _BV(PC1)) ? ECHO_READY : ECHO_WAIT_RISE;
    digitalWrite(TRIG_PIN, HIGH);
  }
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
}

void capture_proximity_echo(bool high) {
  if (echo_state == ECHO_WAIT_RISE && high) {
    echo_rise_us = micros();
    echo_state = ECHO_WAIT_FALL;
  } else if (echo_state == ECHO_WAIT_FALL && !high) {
    const uint32_t now = micros();
    if (now - trigger_us < ECHO_TIMEOUT_US) {
      echo_pulse_us = now - echo_rise_us;
    }
    echo_state = ECHO_READY;
  }
}

bool proximity_echo_pending(void) {
  const echo_state_t state = echo_state;
  return state == ECHO_WAIT_RISE || state == ECHO_WAIT_FALL;
}

bool read_proximity_measurement(proximity_sample_t& sample) {
  bool ready = false;
  uint16_t pulse_us = 0;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (echo_state == ECHO_READY) {
      pulse_us = echo_pulse_us;
      ready = true;
    } else if (echo_state != ECHO_IDLE && micros() - trigger_us >= ECHO_TIMEOUT_US) {
      ready = true;
    }
    if (ready) {
      echo_state = ECHO_IDLE;
    }
  }
  if (ready) {
    sample = {sample_ms, sample_angle_tenths, pulse_us};
  }
  return ready;
}

void activate_proximity_led(void) {
  led_started_ms = millis();
  digitalWrite(PROXIMITY_LED_PIN, HIGH);
  led_on = true;
}

void update_proximity_led(void) {
  if (led_on && millis() - led_started_ms >= LED_ON_MS) {
    digitalWrite(PROXIMITY_LED_PIN, LOW);
    led_on = false;
  }
}
