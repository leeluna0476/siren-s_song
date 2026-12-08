#ifndef SERVO_HPP
#define SERVO_HPP

#include <Arduino.h>

#define SERVO 10

#define MIN 400L
#define MAX 2000L

void setup_servo(byte angle);
void run_servo(byte angle);
uint16_t calculate_ocrb(byte angle);

#endif
