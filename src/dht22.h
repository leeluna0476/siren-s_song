#ifndef DHT22_H
#define DHT22_H

#include <stdint.h>

// Returns relative humidity in %RH, or NAN if the frame is invalid.
float dht22_read_humidity(uint8_t pin);

#endif
