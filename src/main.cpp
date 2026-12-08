#include <Arduino.h>
#include "servo.hpp"

#define MIN 400L
#define MAX 2000L

void setup(void) {
  Serial.begin(9600);
  // pinMode(SERVO, OUTPUT);

  // setup_servo(0);
  pinMode(A0, OUTPUT);
  digitalWrite(A0, HIGH);
}

void loop(void) {}
