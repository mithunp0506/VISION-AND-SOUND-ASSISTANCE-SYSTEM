# Obstacle and Sound Alert Aid for the Visually and Hearing Impaired

An Arduino Nano based assistive prototype. An HC-SR04 ultrasonic sensor detects nearby obstacles and a sound sensor detects surrounding sounds. When either is detected, a buzzer and a vibration motor alert the user together.

![Circuit diagram](images/circuit_diagram.png)

## Features
- Obstacle detection with an HC-SR04 ultrasonic sensor (default range: 50 cm).
- Sound detection with a digital-output sound sensor module (adjustable sensitivity).
- Buzzer and vibration motor activate together when either condition is met.
- Serial monitor output (9600 baud) for testing and calibration.
- Designed for portable use with a rechargeable battery.

## Hardware
See [docs/COMPONENTS.md](docs/COMPONENTS.md) for the full list.

- Arduino Nano
- HC-SR04 ultrasonic sensor
- Sound sensor module with digital output (DO)
- Active buzzer
- Small DC vibration motor
- NPN transistor (or logic-level MOSFET), 1 kΩ resistor and flyback diode for the motor
- Protected rechargeable battery with a matching charger and regulator

## Pin connections

| Device | Pin | Arduino Nano |
|---|---|---|
| HC-SR04 | TRIG | D2 |
| HC-SR04 | ECHO | D3 |
| Sound sensor | DO | D4 |
| Active buzzer | + / control | D5 |
| Motor driver | Base (via 1 kΩ) | D6 |
| All modules | VCC / GND | 5V / GND |

Full wiring and safety notes: [docs/WIRING.md](docs/WIRING.md).

## How to use
1. Wire the circuit as shown in the diagram.
2. Open `main/main.ino` in the Arduino IDE.
3. Select **Arduino Nano**, the correct processor (ATmega328P or Old Bootloader) and port.
4. Upload, then open the Serial Monitor at 9600 baud to check readings.

## Settings in `main.ino`
| Constant | Purpose | Default |
|---|---|---|
| `OBSTACLE_DISTANCE_CM` | Obstacle alert distance | 50 cm |
| `SOUND_ACTIVE_STATE` | `LOW` or `HIGH`, depending on your sound module | `LOW` |
| `LOOP_DELAY_MS` | Delay between readings | 50 ms |

## Assumptions
- Active buzzer (a passive buzzer needs `tone()` code).
- The motor must be driven through a transistor/MOSFET, never directly from a pin.
- Battery voltage and chemistry depend on your build. Use a protected battery with a matching charger and regulator, and never connect a raw battery to the Nano 5V pin.

If your physical build uses different pins, change them in `main.ino` and in the table above.

## How it works
See [docs/WORKING_PRINCIPLE.md](docs/WORKING_PRINCIPLE.md).

## Limitations
This is a prototype, not a certified medical or mobility device. It can miss obstacles or sounds and must not replace a white cane, guide dog, hearing support or any other established safety method.

## Demo
<!-- Add a photo or video of your working prototype here, e.g. ![Prototype](images/prototype.jpg) -->

## License
MIT License. See [LICENSE](LICENSE).
