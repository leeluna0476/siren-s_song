#include "resonance_led.hpp"

#include <Arduino.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

static const uint8_t LED_PIN = 10;  // Active-low, PB2 on Arduino Uno R3
// The CdS divider is assumed to read lower when covered.
static const uint16_t PEDAL_DARK_THRESHOLD = 450;
static const uint16_t PEDAL_LIGHT_THRESHOLD = 500;
static const uint16_t MIN_PEDAL_FADE_MS = 800;
static const uint16_t MAX_PEDAL_HOLD_MS = 1600;
static const uint16_t RELEASE_FADE_MS = 180;
static const uint16_t FULL_BRIGHTNESS = UINT8_MAX * 256U;

static volatile uint8_t pwm_brightness;
static unsigned long last_update_ms;
static uint16_t pedal_hold_ms;
static uint16_t brightness;
static bool pedal_covered;
static bool buzzer_was_playing;
static bool pedal_released_during_fade;

// D9 and D10 share Timer1. Timer2 drives software PWM on PB2 instead.
ISR(TIMER2_OVF_vect) {
  const uint8_t duty = pwm_brightness;
  OCR2B = duty;
  TIFR2 = _BV(OCF2B);
  if (TCNT2 < duty) {
    PORTB &= (uint8_t)~_BV(PORTB2);
  } else {
    PORTB |= _BV(PORTB2);
  }
  TIMSK2 |= _BV(OCIE2B);
}

ISR(TIMER2_COMPB_vect) {
  PORTB |= _BV(PORTB2);
}

static void write_led_brightness(uint8_t duty) {
  if (duty == pwm_brightness) {
    return;
  }

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    pwm_brightness = duty;
    if (duty == 0 || duty == UINT8_MAX) {
      TIMSK2 &= (uint8_t)~(_BV(TOIE2) | _BV(OCIE2B));
      if (duty == 0) {
        PORTB |= _BV(PORTB2);
      } else {
        PORTB &= (uint8_t)~_BV(PORTB2);
      }
    } else if (!(TIMSK2 & _BV(TOIE2))) {
      TIFR2 = _BV(TOV2);
      TIMSK2 |= _BV(TOIE2);
    }
  }
}

void setup_resonance_led(void) {
  PORTB |= _BV(PORTB2);
  pinMode(LED_PIN, OUTPUT);

  TCCR2B = 0;
  TCCR2A = 0;  // Normal mode, with hardware PWM outputs disconnected.
  TIMSK2 = 0;
  TCNT2 = 0;
  TCCR2B = _BV(CS22) | _BV(CS21);  // Prescaler 256, about 244 Hz per PWM cycle.
  last_update_ms = millis();
}

void update_resonance_led(bool buzzer_playing, uint16_t pedal_raw) {
  const unsigned long now = millis();
  const unsigned long elapsed_ms = now - last_update_ms;
  last_update_ms = now;

  const bool pedal_was_covered = pedal_covered;
  pedal_covered = pedal_raw <= PEDAL_DARK_THRESHOLD ||
                  (pedal_was_covered && pedal_raw < PEDAL_LIGHT_THRESHOLD);
  if (pedal_covered && pedal_was_covered) {
    pedal_hold_ms += min(elapsed_ms, (unsigned long)(MAX_PEDAL_HOLD_MS - pedal_hold_ms));
  } else {
    pedal_hold_ms = 0;
  }

  if (buzzer_playing) {
    brightness = FULL_BRIGHTNESS;
    pedal_released_during_fade = false;
  } else if (buzzer_was_playing) {
    if (!pedal_covered) {
      brightness = 0;
    }
  } else if (brightness != 0) {
    pedal_released_during_fade |= !pedal_covered;
    if (elapsed_ms != 0) {
      const uint16_t fade_ms = pedal_released_during_fade ? RELEASE_FADE_MS
                                                        : MIN_PEDAL_FADE_MS + pedal_hold_ms;
      const uint16_t drop = min(elapsed_ms, (unsigned long)fade_ms) * FULL_BRIGHTNESS / fade_ms;
      brightness -= min(brightness, drop);
    }
  }

  buzzer_was_playing = buzzer_playing;
  write_led_brightness(brightness / 256U);
}
