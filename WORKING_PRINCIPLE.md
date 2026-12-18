# Working Principle

The system has two alert inputs and two alert outputs.

## Obstacle detection
The HC-SR04 sends an ultrasonic pulse and measures the time its echo takes to return. The Arduino converts this to distance. If an object is within the threshold (default 50 cm), the obstacle condition becomes active.

## Sound detection
The sound sensor module monitors the surrounding sound level, and its onboard potentiometer sets the sensitivity. When its digital output shows the threshold was crossed, the Arduino marks sound as detected.

## Alert mechanism
- Obstacle detected OR sound detected: buzzer ON and vibration motor ON.
- Neither detected: buzzer OFF and vibration motor OFF.

The motor is switched by a transistor or MOSFET so its current does not pass through an Arduino pin.

## Limitation
This is a prototype aid, not a certified medical or mobility device. It may miss obstacles or sounds and must not replace a white cane, guide dog, hearing support or other established safety method.
