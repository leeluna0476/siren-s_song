#include "buzz.hpp"

#include <Arduino.h>
#include <avr/io.h>

#define BUZZER_PIN 9  // PB1 / OC1A on Arduino Uno R3

// The array index is the CS12:CS10 value in TCCR1B.
static const uint16_t TIMER1_PRESCALERS[] = {0, 1, 8, 64, 256, 1024};
static uint16_t current_frequency_hz = 0;

void setup_buzzer(void) {
  TCCR1B = 0;
  TCCR1A = 0;
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);
  current_frequency_hz = 0;
}

void play_buzzer(uint16_t frequency_hz) {
  if (frequency_hz == current_frequency_hz) {
    return;
  }
  current_frequency_hz = frequency_hz;

  // OCR1A is updated immediately in CTC mode. Restart from zero on each note change.
  TCCR1B = 0;
  TCCR1A = 0;
  if (frequency_hz == 0) {
    return;
  }

  for (uint8_t clock_select = 1;
       clock_select < sizeof(TIMER1_PRESCALERS) / sizeof(TIMER1_PRESCALERS[0]); ++clock_select) {
    // Each compare match toggles OC1A, so a full period takes two matches.
    const uint32_t divisor = 2UL * TIMER1_PRESCALERS[clock_select] * frequency_hz;
    const uint32_t timer_ticks = (F_CPU + divisor / 2) / divisor;
    if (timer_ticks > UINT16_MAX + 1UL) {
      continue;
    }

    TCNT1 = 0;
    OCR1A = (uint16_t)(timer_ticks - 1);
    TIFR1 = _BV(OCF1A);
    TCCR1A = _BV(COM1A0);
    TCCR1B = _BV(WGM12) | clock_select;
    return;
  }
}
