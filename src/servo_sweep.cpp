#include "servo_sweep.hpp"

#include <Arduino.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

static const uint8_t SERVO_PIN = 11;  // PB3 / OC2A on Arduino Uno R3
static const uint16_t TICK_US = 16;   // 16 MHz / 256
static const uint16_t FRAME_TICKS = 20000 / TICK_US;
static const uint16_t MIN_PULSE_US = 1000;
static const uint16_t CENTER_PULSE_US = 1500;
static const uint16_t MAX_PULSE_US = 2000;
static const uint8_t FRAMES_PER_SEGMENT = 50;
static const uint8_t FRAMES_PER_SWEEP = 4 * FRAMES_PER_SEGMENT;
static const uint8_t COMPARE_CLEAR = _BV(COM2A1);
static const uint8_t COMPARE_SET = _BV(COM2A1) | _BV(COM2A0);

static volatile uint8_t matches_remaining;
static volatile uint8_t last_compare_tick;
static volatile bool pulse_high;
static volatile bool low_cycle_ready;
static volatile uint16_t target_pulse_us;
static uint8_t frame_index;
static uint8_t pulse_ticks;

static uint16_t pulse_us_for_frame(uint8_t frame) {
  const uint16_t endpoints[] = {
      CENTER_PULSE_US, MIN_PULSE_US, CENTER_PULSE_US, MAX_PULSE_US, CENTER_PULSE_US};
  const uint8_t segment = frame / FRAMES_PER_SEGMENT;
  const uint8_t progress = frame % FRAMES_PER_SEGMENT;
  const int16_t change = (int16_t)endpoints[segment + 1] - endpoints[segment];
  return endpoints[segment] + change * progress / FRAMES_PER_SEGMENT;
}

static void schedule_edge(uint16_t ticks, uint8_t output_mode) {
  // In Normal mode the 8-bit counter wraps every 4.096 ms. Intermediate
  // matches keep OC2A LOW until the final match of a long LOW interval.
  const uint8_t remainder = ticks % 256;
  OCR2A += remainder;
  matches_remaining = ticks / 256 + (remainder != 0);
  TCCR2A = matches_remaining == 1 ? output_mode : COMPARE_CLEAR;
}

ISR(TIMER2_COMPA_vect) {
  last_compare_tick = OCR2A;
  if (--matches_remaining != 0) {
    low_cycle_ready = true;
    if (matches_remaining == 1) {
      TCCR2A = COMPARE_SET;
    }
    return;
  }

  // The OC2A hardware has already changed D11 at the compare match.
  pulse_high = !pulse_high;
  low_cycle_ready = false;
  if (pulse_high) {
    const uint16_t pulse_us = pulse_us_for_frame(frame_index);
    target_pulse_us = pulse_us;
    pulse_ticks = (pulse_us + TICK_US / 2) / TICK_US;
    frame_index = (frame_index + 1) % FRAMES_PER_SWEEP;
    schedule_edge(pulse_ticks, COMPARE_CLEAR);
  } else {
    schedule_edge(FRAME_TICKS - pulse_ticks, COMPARE_SET);
  }
}

void setup_servo_sweep(void) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    PORTB &= (uint8_t)~_BV(PORTB3);
    pinMode(SERVO_PIN, OUTPUT);
    // Timer2 is shared with the resonance LED, which uses overflow and compare B.
    TCCR2B = 0;
    TCCR2A = COMPARE_CLEAR;
    TCCR2B = _BV(FOC2A);  // Initialize the OC2A output latch to LOW.
    TCNT2 = 0;
    OCR2A = 16;          // First center pulse starts after 256 us.
    frame_index = 0;
    target_pulse_us = CENTER_PULSE_US;
    pulse_high = false;
    low_cycle_ready = false;
    matches_remaining = 1;
    TIFR2 = _BV(OCF2A);
    TCCR2A = COMPARE_SET;
    TIMSK2 |= _BV(OCIE2A);
    TCCR2B = _BV(CS22) | _BV(CS21);  // Normal mode, prescaler 256.
  }
}

uint16_t servo_target_angle_tenths(void) {
  uint16_t pulse_us;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    pulse_us = target_pulse_us;
  }
  // The 1000 us span corresponds to 1800 tenths of a degree.
  return (pulse_us - MIN_PULSE_US) * 9 / 5;
}

bool servo_has_time(uint16_t duration_us) {
  bool available = false;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    const uint8_t now = TCNT2;
    const uint16_t next_match_ticks = (uint8_t)(OCR2A - now);
    const uint16_t next_edge_ticks = next_match_ticks + (matches_remaining - 1U) * 256U;
    const bool compare_pending = (TIFR2 & _BV(OCF2A)) != 0;
    if (!pulse_high && !compare_pending && next_match_ticks != 0 &&
        (uint32_t)next_edge_ticks * TICK_US > (uint32_t)duration_us + 200) {
      if (duration_us < 4096) {
        // NeoPixel masks interrupts. Finish its transmission before the next match.
        available = next_match_ticks * TICK_US > duration_us + 200U;
      } else {
        // Begin a normal DHT22 read just after an intermediate LOW match.
        // Its ~2.1 ms start signal precedes the interrupt mask, so the normal
        // <=5 ms reply crosses only one 4.096 ms compare period.
        available = low_cycle_ready && (uint8_t)(now - last_compare_tick) < 16;
      }
    }
  }
  return available;
}
