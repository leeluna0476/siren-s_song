# PINOUT
# INPUT
|PIN\_NAME|PIN\_NO|Description|
|---|---|---|
|SW0|D8|C4|
|SW1|D7|D4|
|SW2|D6|E4|
|SW3|D5|F4|
|SW4|D4|G4|
|SW5|D3|A4|
|SW6|D2|B4|
|SW7|A4|# (Toggle)|
|SW8|A5|Octave (Toggle: 0=Oct4, 1: Oct5)|
|ILL|A2|Pedal (Only visualized. No effect to the sound.)|
|DHT|A3|A Noise to the sound.|
|ECHO|A1|Echo from the HC-SR04 ultrasonic sensor.|

# OUTPUT
|PIN\_NAME|PIN\_NO|Description|
|---|---|---|
|SND|D9|PWM. A Buzzer that outputs the sound.|
|LED|D10|Active-low PWM. An LED that shows the resonance of the sound.|
|NEO|D12|Data input (DIN) for the 16-pixel GRBW ring with 12 note positions.|
|SERVO|D11|Reserved for the ultrasonic sensor mount.|
|TRIG|A0|Trigger for the HC-SR04 ultrasonic sensor.|
|PROXIMITY_LED|D13|Active-high LED. Lights for 1 second when an object enters the 50 cm range.|

Connect the HC-SR04 to 5V and GND. Connect D13 to the LED anode through a 220–330 Ω resistor and connect the cathode to GND.
