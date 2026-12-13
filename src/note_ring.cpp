#include "note_ring.hpp"

#include <Adafruit_NeoPixel.h>
#include <Arduino.h>

#include "proximity_led.hpp"
#include "servo_sweep.hpp"

static const uint8_t LED_NO = 16;
static const uint8_t NEO_PIN = 12;
static const uint8_t NOTES_PER_GROUP = 3;
static const unsigned long HOLD_MS = 500;

// Packed RGB colors. The white channel is zero and RGB channels stay at or below 127.
static const uint32_t NOTE_COLORS[PITCH_CLASS_COUNT] = {
    0x500000,  // C
    0x540000,  // C#
    0x590000,  // D
    0x5D0001,  // D#
    0x620102,  // E
    0x660204,  // F
    0x6A050C,  // F#
    0x6E0A17,  // G
    0x721024,  // G#
    0x771632,  // A
    0x7B1C42,  // A#
    0x7F2454,  // B
};

static Adafruit_NeoPixel ring(LED_NO, NEO_PIN, NEO_GRBW + NEO_KHZ800);

struct pixel_state {
  unsigned long note_ended_at_ms;
  bool active;
};

static struct pixel_state pixels[PITCH_CLASS_COUNT];
static pitch_class_t last_pitch_class = NO_PITCH;
static bool output_pending;

static uint8_t note_pixel_index(uint8_t pitch_index) {
  // Skip one physical pixel after each group of three notes.
  return pitch_index + pitch_index / NOTES_PER_GROUP;
}

void setup_note_ring(void) {
  ring.begin();
  ring.clear();
  ring.show();
}

void update_note_ring(pitch_class_t pitch_class) {
  const unsigned long now = millis();
  bool changed = false;

  if (pitch_class != last_pitch_class) {
    if (last_pitch_class < PITCH_CLASS_COUNT) {
      pixels[last_pitch_class].note_ended_at_ms = now;
    }
    if (pitch_class < PITCH_CLASS_COUNT && !pixels[pitch_class].active) {
      pixels[pitch_class].active = true;
      ring.setPixelColor(note_pixel_index(pitch_class), NOTE_COLORS[pitch_class]);
      changed = true;
    }
    last_pitch_class = pitch_class;
  }

  for (uint8_t pitch_index = 0; pitch_index < PITCH_CLASS_COUNT; ++pitch_index) {
    struct pixel_state& pixel = pixels[pitch_index];
    // The currently playing note stays lit until its own hold window begins.
    if (pixel.active && pitch_index != pitch_class && now - pixel.note_ended_at_ms >= HOLD_MS) {
      pixel.active = false;
      ring.setPixelColor(note_pixel_index(pitch_index), 0);
      changed = true;
    }
  }

  output_pending |= changed;
  // The NeoPixel write masks interrupts, including the echo capture interrupt.
  if (output_pending && !proximity_echo_pending() && servo_has_time(1000)) {
    ring.show();
    output_pending = false;
  }
}
