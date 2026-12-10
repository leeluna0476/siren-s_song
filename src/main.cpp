#include <Arduino.h>

#include "buzz.hpp"
#include "instrument.hpp"
#include "note_ring.hpp"
#include "resonance_led.hpp"

void setup(void) {
  setup_instrument();
  setup_buzzer();
  setup_resonance_led();
  setup_note_ring();
}

void loop(void) {
  update_instrument_toggles();
  const instrument_state_t instrument = read_instrument();
  const uint16_t output_frequency_hz =
      apply_humidity_noise(instrument.frequency_hz, instrument.humidity_delta_pp);
  play_buzzer(output_frequency_hz);
  update_resonance_led(output_frequency_hz != 0, instrument.pedal_raw);
  update_note_ring(instrument.pitch_class);
}
