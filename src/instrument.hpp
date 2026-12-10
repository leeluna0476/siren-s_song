#ifndef INSTRUMENT_HPP
#define INSTRUMENT_HPP

#include <stdint.h>

// Pitch classes are ordered chromatically from C and shared by both octaves.
typedef enum {
  PITCH_C,
  PITCH_C_SHARP,
  PITCH_D,
  PITCH_D_SHARP,
  PITCH_E,
  PITCH_F,
  PITCH_F_SHARP,
  PITCH_G,
  PITCH_G_SHARP,
  PITCH_A,
  PITCH_A_SHARP,
  PITCH_B,
  PITCH_CLASS_COUNT,
  NO_PITCH = 0xFF,
} pitch_class_t;

typedef struct {
  pitch_class_t pitch_class;
  uint16_t frequency_hz;
  float humidity_delta_pp;
  uint16_t pedal_raw;
} instrument_state_t;

void setup_instrument(void);
void update_instrument_toggles(void);
instrument_state_t read_instrument(void);
uint16_t apply_humidity_noise(uint16_t frequency_hz, float humidity_delta_pp);

#endif
