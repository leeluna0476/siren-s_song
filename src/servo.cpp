#include "servo.hpp"

void setup_servo(byte angle) {
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;

  ICR1 = 20000;
  run_servo(angle);

  TCCR1A = _BV(COM1B1);
  TCCR1B = _BV(WGM13) | _BV(CS11); // prescaler 8
}

// angle: [0, 180]deg
void run_servo(byte angle) {
  OCR1B = calculate_ocrb(angle);
}

uint16_t calculate_ocrb(byte angle) {
  return MIN + (angle * MAX + 90) / 180;
}
