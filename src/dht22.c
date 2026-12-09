#include "dht22.h"

#include <Arduino.h>
#include <math.h>
#include <util/atomic.h>

enum {
  DHT22_START_LOW_US = 1100,
  DHT22_PULSE_TIMEOUT_LOOPS = 1000,
  DHT22_FRAME_BYTES = 5,
};

static uint16_t count_pulse(volatile const uint8_t *input, uint8_t mask, uint8_t level) {
  uint16_t count = 0;
  while ((*input & mask) == level && count < DHT22_PULSE_TIMEOUT_LOOPS) {
    ++count;
  }
  return count;
}

static bool read_frame(volatile const uint8_t *input, uint8_t mask, uint8_t *frame) {
  // The released line is high before the sensor's low and high response pulses.
  if (count_pulse(input, mask, mask) == DHT22_PULSE_TIMEOUT_LOOPS ||
      count_pulse(input, mask, 0) == DHT22_PULSE_TIMEOUT_LOOPS ||
      count_pulse(input, mask, mask) == DHT22_PULSE_TIMEOUT_LOOPS) {
    return false;
  }

  for (uint8_t byte_index = 0; byte_index < DHT22_FRAME_BYTES; ++byte_index) {
    uint8_t value = 0;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      const uint16_t low = count_pulse(input, mask, 0);
      const uint16_t high = count_pulse(input, mask, mask);
      if (low == DHT22_PULSE_TIMEOUT_LOOPS || high == DHT22_PULSE_TIMEOUT_LOOPS) {
        return false;
      }
      // Each bit has a roughly 50 us low pulse. A longer high pulse encodes 1.
      value = (value << 1) | (high > low);
    }
    frame[byte_index] = value;
  }
  return true;
}

float dht22_read_humidity(uint8_t pin) {
  volatile const uint8_t *input = portInputRegister(digitalPinToPort(pin));
  const uint8_t mask = digitalPinToBitMask(pin);
  uint8_t frame[DHT22_FRAME_BYTES];
  bool received = false;

  digitalWrite(pin, LOW);
  pinMode(pin, OUTPUT);
  delayMicroseconds(DHT22_START_LOW_US);

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    pinMode(pin, INPUT_PULLUP);
    received = read_frame(input, mask, frame);
  }

  if (!received || (uint8_t)(frame[0] + frame[1] + frame[2] + frame[3]) != frame[4]) {
    return NAN;
  }
  const uint16_t humidity_tenths = ((uint16_t)frame[0] << 8) | frame[1];
  return humidity_tenths / 10.0f;
}
