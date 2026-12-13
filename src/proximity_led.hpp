#pragma once

#include <stdint.h>

struct proximity_sample_t {
  uint32_t sample_ms;
  uint16_t angle_tenths;
  uint16_t echo_us;
};

void setup_proximity_led(void);
void update_proximity_led(void);
void activate_proximity_led(void);

void start_proximity_measurement(void);
bool read_proximity_measurement(proximity_sample_t& sample);
bool proximity_echo_pending(void);
void capture_proximity_echo(bool high);
