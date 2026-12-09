#ifndef RESONANCE_LED_HPP
#define RESONANCE_LED_HPP

#include <stdint.h>

void setup_resonance_led(void);
void update_resonance_led(bool buzzer_playing, uint16_t pedal_raw);

#endif
