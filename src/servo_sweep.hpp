#ifndef SERVO_SWEEP_HPP
#define SERVO_SWEEP_HPP

#include <stdint.h>

void setup_servo_sweep(void);
bool servo_has_time(uint16_t duration_us);
uint16_t servo_target_angle_tenths(void);

#endif
