#include "instrument.hpp"

#include <Arduino.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

#define PEDAL_PIN A2
#define HUMIDITY_PIN A3
// A4 and A5 use the same bit positions in PINC and PCMSK1.
#define SHARP_TOGGLE_MASK _BV(PCINT12)
#define OCTAVE_TOGGLE_MASK _BV(PCINT13)
#define TOGGLE_PIN_MASK (SHARP_TOGGLE_MASK | OCTAVE_TOGGLE_MASK)
#define TOGGLE_DEBOUNCE_MS 200UL

typedef enum {
  SW0 = 8,
  SW1 = 7,
  SW2 = 6,
  SW3 = 5,
  SW4 = 4,
  SW5 = 3,
  SW6 = 2,
  SW7 = A4,  // Sharp selector
  SW8 = A5,  // Octave selector
} switch_pin_t;

typedef enum {
  FREQUENCY_SILENCE = 0,
  FREQUENCY_C4 = 262,
  FREQUENCY_C_SHARP4 = 277,
  FREQUENCY_D4 = 294,
  FREQUENCY_D_SHARP4 = 311,
  FREQUENCY_E4 = 330,
  FREQUENCY_F4 = 349,
  FREQUENCY_F_SHARP4 = 370,
  FREQUENCY_G4 = 392,
  FREQUENCY_G_SHARP4 = 415,
  FREQUENCY_A4 = 440,
  FREQUENCY_A_SHARP4 = 466,
  FREQUENCY_B4 = 494,
  FREQUENCY_C5 = 523,
  FREQUENCY_C_SHARP5 = 554,
  FREQUENCY_D5 = 587,
  FREQUENCY_D_SHARP5 = 622,
  FREQUENCY_E5 = 659,
  FREQUENCY_F5 = 698,
  FREQUENCY_F_SHARP5 = 740,
  FREQUENCY_G5 = 784,
  FREQUENCY_G_SHARP5 = 831,
  FREQUENCY_A5 = 880,
  FREQUENCY_A_SHARP5 = 932,
  FREQUENCY_B5 = 988,
  FREQUENCY_C6 = 1047,
} note_frequency_t;

struct note_switch {
  switch_pin_t pin;
  pitch_class_t pitch_class;
};

// Scan the highest notes first to resolve chords on the single buzzer.
static const struct note_switch NOTE_SWITCHES[] = {
    {SW6, PITCH_B}, {SW5, PITCH_A}, {SW4, PITCH_G}, {SW3, PITCH_F},
    {SW2, PITCH_E}, {SW1, PITCH_D}, {SW0, PITCH_C},
};

// Ascending semitones from C4. C6 is available when B5 is sharpened.
static const note_frequency_t NOTE_FREQUENCIES[] = {
    FREQUENCY_C4, FREQUENCY_C_SHARP4, FREQUENCY_D4, FREQUENCY_D_SHARP4,
    FREQUENCY_E4, FREQUENCY_F4, FREQUENCY_F_SHARP4, FREQUENCY_G4,
    FREQUENCY_G_SHARP4, FREQUENCY_A4, FREQUENCY_A_SHARP4, FREQUENCY_B4,
    FREQUENCY_C5, FREQUENCY_C_SHARP5, FREQUENCY_D5, FREQUENCY_D_SHARP5,
    FREQUENCY_E5, FREQUENCY_F5, FREQUENCY_F_SHARP5, FREQUENCY_G5,
    FREQUENCY_G_SHARP5, FREQUENCY_A5, FREQUENCY_A_SHARP5, FREQUENCY_B5,
    FREQUENCY_C6,
};

static volatile uint8_t sw_event = 0;
static volatile uint8_t prev_pinc;
static volatile unsigned long last_sharp_press;
static volatile unsigned long last_octave_press;
static uint8_t toggle_modes = 0;

ISR(PCINT1_vect) {
  const uint8_t now = PINC & TOGGLE_PIN_MASK;
  const uint8_t falling_edges = prev_pinc & (uint8_t)~now;
  prev_pinc = now;

  if (falling_edges == 0) {
    return;
  }
  const unsigned long press_time = millis();

  // Keep the parity of the accepted presses until the loop takes the snapshot.
  if ((falling_edges & SHARP_TOGGLE_MASK) && press_time - last_sharp_press >= TOGGLE_DEBOUNCE_MS) {
    last_sharp_press = press_time;
    sw_event ^= SHARP_TOGGLE_MASK;
  }
  if ((falling_edges & OCTAVE_TOGGLE_MASK) && press_time - last_octave_press >= TOGGLE_DEBOUNCE_MS) {
    last_octave_press = press_time;
    sw_event ^= OCTAVE_TOGGLE_MASK;
  }
}

static bool switch_is_on(switch_pin_t pin) {
  return digitalRead(pin) == LOW;
}

void setup_instrument(void) {
  for (size_t index = 0; index < sizeof(NOTE_SWITCHES) / sizeof(NOTE_SWITCHES[0]); ++index) {
    pinMode(NOTE_SWITCHES[index].pin, INPUT_PULLUP);
  }
  pinMode(SW7, INPUT_PULLUP);
  pinMode(SW8, INPUT_PULLUP);
  pinMode(PEDAL_PIN, INPUT);
  pinMode(HUMIDITY_PIN, INPUT);

  const unsigned long first_press_time = millis() - TOGGLE_DEBOUNCE_MS;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    last_sharp_press = first_press_time;
    last_octave_press = first_press_time;
    sw_event = 0;
    toggle_modes = 0;
    PCMSK1 |= TOGGLE_PIN_MASK;
    PCIFR = _BV(PCIF1);
    prev_pinc = PINC & TOGGLE_PIN_MASK;
    PCICR |= _BV(PCIE1);
  }
}

void update_instrument_toggles(void) {
  uint8_t events = 0;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    events = sw_event;
    sw_event = 0;
  }
  toggle_modes ^= events;
}

instrument_state_t read_instrument(void) {
  const uint16_t humidity_raw = analogRead(HUMIDITY_PIN);
  const uint16_t pedal_raw = analogRead(PEDAL_PIN);
  instrument_state_t instrument = {NO_PITCH, FREQUENCY_SILENCE, humidity_raw, pedal_raw};
  for (size_t index = 0; index < sizeof(NOTE_SWITCHES) / sizeof(NOTE_SWITCHES[0]); ++index) {
    const struct note_switch key = NOTE_SWITCHES[index];
    if (switch_is_on(key.pin)) {
      const uint8_t semitone = key.pitch_class + ((toggle_modes & SHARP_TOGGLE_MASK) != 0);
      const uint8_t octave_offset = (toggle_modes & OCTAVE_TOGGLE_MASK) ? PITCH_CLASS_COUNT : 0;
      instrument.pitch_class = (pitch_class_t)(semitone % PITCH_CLASS_COUNT);
      instrument.frequency_hz = NOTE_FREQUENCIES[octave_offset + semitone];
      break;
    }
  }
  return instrument;
}

uint16_t apply_humidity_noise(uint16_t frequency_hz, uint16_t humidity_raw) {
  (void)humidity_raw;
  return frequency_hz;
}
