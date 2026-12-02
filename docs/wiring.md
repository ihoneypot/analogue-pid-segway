# Wiring the LOLIN C3 Mini, L298N and 12 V Modelcraft motors

Use the GPIO numbers on the LOLIN pinout and check the labels on the L298N module. Remove the **ENA** and **ENB** jumpers before attaching the two ESP32 PWM wires. Connect each PWM wire to the module's enable input. Fit a 10 kΩ pull-down from each enable input to ground so the bridges stay disabled during reset. The L298N accepts the ESP32's 3.3 V control signals with its logic supply powered at 5 V. [WEMOS C3 Mini pinout](https://docs.wemos.cc/en/latest/c3/c3_mini_1_0_0.html) · [ST L298 datasheet, pp. 4–5](https://www.st.com/resource/en/datasheet/l298.pdf#page=4)

| LOLIN C3 Mini or supply | Connection |
| --- | --- |
| GPIO 5 | L298N ENA, left PWM |
| GPIO 3 | L298N IN1 |
| GPIO 0 | L298N IN2 |
| GPIO 10 | L298N ENB, right PWM |
| GPIO 4 | L298N IN3 |
| GPIO 1 | L298N IN4 |
| GPIO 6 | MPU6050 SDA |
| GPIO 7 | MPU6050 SCL |
| ESP32 3V3 | MPU6050 supply when the breakout supports 3.3 V |
| Common ground | ESP32 GND, L298N GND, MPU6050 GND and supply returns |
| Switched and fused regulated 12 V | L298N motor supply `VS` or `+12V` |
| Regulated 5 V | L298N logic `VSS`, often the `+5V` terminal with the regulator jumper removed |
| Left RB350050-0A101R leads | L298N OUT1 and OUT2 |
| Right RB350050-0A101R leads | L298N OUT3 and OUT4 |

For modules with an onboard logic regulator, check the board markings before feeding the `+5V` terminal. Use one logic source. For external 5 V, remove the regulator-enable jumper, often labelled `5V-EN`, and verify that the terminal is now a logic input. This jumper is separate from ENA and ENB. Keep the ESP32 on USB. Check that the module has the flyback diodes shown in the ST application circuit. [ST L298 datasheet, pp. 8–9](https://www.st.com/resource/en/datasheet/l298.pdf#page=8)

The RB350050-0A101R is a 12 V, 50:1 brushed gearmotor. The drawing specifies 120 RPM and up to 80 mA free-running, 100 RPM at 250 mA under the specified load, and 1.5 A at stall per motor. Size the 12 V supply and wiring for the two motors' startup demand. Use a current-limited supply and physical motor cutoff during commissioning. The L298N dissipates power in its output transistors, so verify heatsink temperature during loaded tests. [Modelcraft motor datasheet, p. 3](https://asset.conrad.com/media10/add/160267/c1/-/nl/000227552DS02/datenblatt-227552-modelcraft-rb350050-0a101r-getriebemotor-12-v-150.pdf#page=3) · [ST L298 electrical and thermal limits](https://www.st.com/resource/en/datasheet/l298.pdf#page=3)

Set MPU6050 AD0 low for I²C address `0x68`. Verify SDA and SCL idle at 3.3 V. Add pull-ups to 3.3 V if the breakout lacks them. [MPU6050 register map](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf)

PWM defaults to 4 kHz on ENA and ENB. Both enables go low at zero command, disarm, emergency stop or tilt shutdown, leaving the motors free to coast. The firmware reports commanded PWM. Set minimum duty for these motors after observing both directions on the bench. [Calibration and bench checks](bringup.md)

## Legacy Arduino Motor Shield Rev3

The separate L298P shield backend uses Arduino shield signals for PWM, direction and brake. Its ESP32 pins are GPIO 3/0/5 for left and GPIO 4/1/10 for right. The shield pairs are D3/D12/D9 and D11/D13/D8. Power the shield logic at 5 V and use non-inverting 5 V TTL-input buffers such as SN74AHCT125. Give the buffer inputs pull-downs and tie unused inputs to defined levels. Verify the shield's Vin Connect link before applying separate motor power. Optional sense outputs A0/A1 require scaled ADC1 inputs and calibration through the legacy pin map in `board.h`. [Arduino shield specifications](https://store.arduino.cc/products/arduino-motor-shield-rev3) · [Arduino shield schematic](https://docs.arduino.cc/resources/schematics/A000079-schematics.pdf) · [AHCT125 datasheet](https://www.ti.com/lit/ds/symlink/sn74ahct125.pdf)
