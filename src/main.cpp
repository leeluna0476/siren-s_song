#include <Arduino.h>

#include "buzz.hpp"
#include "instrument.hpp"
#include "note_ring.hpp"
#include "resonance_led.hpp"

// 임시 테스트용 릴레이 출력. 발사 기구에서 분리한 모터를 확인할 때 사용한다.
static const uint8_t RELAY_TEST_PIN = 13;

void setup(void) {
  // 임시 릴레이 테스트 초기화
  digitalWrite(RELAY_TEST_PIN, LOW);
  pinMode(RELAY_TEST_PIN, OUTPUT);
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
  const bool is_playing = output_frequency_hz != 0;
  play_buzzer(output_frequency_hz);
  // 임시 릴레이 테스트 출력
  digitalWrite(RELAY_TEST_PIN, is_playing ? HIGH : LOW);
  update_resonance_led(is_playing, instrument.pedal_raw);
  update_note_ring(instrument.pitch_class);
}
