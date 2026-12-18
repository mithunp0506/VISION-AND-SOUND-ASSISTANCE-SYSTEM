# Wiring and Circuit Notes

The pin mapping below matches `main/main.ino`. See `images/circuit_diagram.png` for the diagram.

## 1. Signal connections

| Component | Pin | Connect to |
|---|---|---|
| HC-SR04 | VCC | Nano 5V |
| HC-SR04 | GND | Nano GND |
| HC-SR04 | TRIG | Nano D2 |
| HC-SR04 | ECHO | Nano D3 |
| Sound sensor | VCC | Supply required by the module (commonly 5V) |
| Sound sensor | GND | Common GND |
| Sound sensor | DO | Nano D4 |
| Active buzzer | + / control | Nano D5 (use a driver if its current exceeds the pin rating) |
| Active buzzer | − | GND |
| Motor driver | Base/gate through resistor | Nano D6 |

## 2. Vibration motor driver (required)

Do not connect a vibration motor directly to D6. A small motor can draw more current than an Arduino pin can safely supply.

Using an NPN transistor:
- Motor positive to the motor supply positive.
- Motor negative to the transistor collector.
- Transistor emitter to common GND.
- Nano D6 to a 1 kΩ resistor to the transistor base.
- Flyback diode across the motor: cathode (striped end) to motor positive, anode to motor negative/collector.
- Join the Nano GND and motor-supply GND.
- Check the motor current against the transistor and diode ratings. A logic-level MOSFET can be used instead.

## 3. Battery safety

Use a protected rechargeable battery, a charger made for that exact battery chemistry, and a regulated supply suitable for the Nano and motor. Feed the Nano 5V pin only from a truly regulated 5V source; otherwise use the VIN input within its voltage limits. Never connect a raw lithium cell directly to the 5V pin. Do not charge the battery while it powers the circuit unless the power path is designed for it.

## 4. Sound sensor adjustment

If the module has a small potentiometer, turn it to set the detection threshold. The code assumes DO goes LOW when sound is detected. If the Serial Monitor shows the opposite, change `SOUND_ACTIVE_STATE` in `main.ino` from `LOW` to `HIGH`.

## 5. Before powering on
1. Check all VCC and GND connections.
2. Check motor driver and flyback diode polarity.
3. Measure battery voltage and regulator output with a multimeter.
4. Upload the code with the motor supply disconnected first.
5. Test the sensor outputs, then connect the motor supply and test the alerts.
