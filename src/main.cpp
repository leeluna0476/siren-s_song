#include <Arduino.h>

#include "buzz.hpp"
#include "instrument.hpp"

void setup(void) {
  setup_instrument();
  setup_buzzer();
}

void loop(void) {
  update_instrument_toggles();
  const instrument_state_t instrument = read_instrument();
  uint16_t output_frequency_hz = instrument.frequency_hz;
  if (output_frequency_hz != 0) {
    output_frequency_hz = apply_humidity_noise(output_frequency_hz, instrument.humidity_raw);
  }
  play_buzzer(output_frequency_hz);
}
