#include "buzz.hpp"

#include <Arduino.h>
#include <avr/io.h>

#define BUZZER_PIN 11  // PB3 / OC2A on Arduino Uno R3

// The array index is the CS22:CS20 value in TCCR2B.
static const uint16_t TIMER2_PRESCALERS[] = {0, 1, 8, 32, 64, 128, 256, 1024};
static uint16_t current_frequency_hz = 0;

void setup_buzzer(void) {
  TCCR2B = 0;
  TCCR2A = _BV(WGM21);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);
  current_frequency_hz = 0;
}

void play_buzzer(uint16_t frequency_hz) {
  if (frequency_hz == current_frequency_hz) {
    return;
  }
  current_frequency_hz = frequency_hz;

  // OCR2A is updated immediately in CTC mode. Restart from zero on each note change.
  TCCR2B = 0;
  TCCR2A = _BV(WGM21);
  if (frequency_hz == 0) {
    return;
  }

  for (uint8_t clock_select = 1;
       clock_select < sizeof(TIMER2_PRESCALERS) / sizeof(TIMER2_PRESCALERS[0]); ++clock_select) {
    // Each compare match toggles OC2A, so a full period takes two matches.
    const uint32_t divisor = 2UL * TIMER2_PRESCALERS[clock_select] * frequency_hz;
    const uint32_t timer_ticks = (F_CPU + divisor / 2) / divisor;
    if (timer_ticks > UINT8_MAX + 1U) {
      continue;
    }

    TCNT2 = 0;
    OCR2A = (uint8_t)(timer_ticks - 1);
    TIFR2 = _BV(OCF2A);
    TCCR2A = _BV(WGM21) | _BV(COM2A0);
    TCCR2B = clock_select;
    return;
  }
}
