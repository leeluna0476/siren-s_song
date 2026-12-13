#include <Arduino.h>

#include "buzz.hpp"
#include "instrument.hpp"
#include "note_ring.hpp"
#include "proximity_led.hpp"
#include "resonance_led.hpp"
#include "serial_protocol.hpp"
#include "servo_sweep.hpp"

void setup(void) {
  setup_instrument();
  setup_buzzer();
  setup_resonance_led();
  setup_note_ring();
  setup_proximity_led();
  setup_servo_sweep();
  setup_serial_protocol();
}

void loop(void) {
  update_proximity_led();
  update_serial_protocol();
  update_instrument_toggles();
  const instrument_state_t instrument = read_instrument();
  const uint16_t output_frequency_hz =
      apply_humidity_noise(instrument.frequency_hz, instrument.humidity_delta_pp);
  const bool is_playing = output_frequency_hz != 0;
  play_buzzer(output_frequency_hz);
  update_resonance_led(is_playing, instrument.pedal_raw);
  update_note_ring(instrument.pitch_class);
}
