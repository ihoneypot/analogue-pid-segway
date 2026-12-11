# Wiring the LOLIN C3 Mini, L298N and JGB37-520 motors

Use the GPIO numbers on the LOLIN pinout and check the labels on the L298N module. Remove the **ENA** and **ENB** jumpers before attaching the ESP32 enable wires. Fit a 10 kΩ pull-down from each enable input to ground so the bridges stay disabled during reset. The L298N accepts the ESP32's 3.3 V control signals with its logic supply powered at 5 V. [WEMOS C3 Mini pinout](https://docs.wemos.cc/en/latest/c3/c3_mini_1_0_0.html) · [ST L298 datasheet, pp. 4–5](https://www.st.com/resource/en/datasheet/l298.pdf#page=4)

Firmware 0.1.11 assigns L298N channel B to the physical left wheel and channel A to the physical right wheel. Verify the motor and encoder inversion settings for each physical side before floor testing.

| LOLIN C3 Mini or supply | Connection |
| --- | --- |
| GPIO 5 | L298N ENA, right enable |
| GPIO 21 (TX) | L298N IN1, right drive PWM |
| GPIO 0 | L298N IN2, right reverse PWM |
| GPIO 10 | L298N ENB, left enable |
| GPIO 2 | L298N IN3, left drive PWM |
| GPIO 8 | L298N IN4, left reverse PWM |
| GPIO 6 | MPU6050 SDA |
| GPIO 7 | MPU6050 SCL |
| ESP32 3V3 | MPU6050 supply when the breakout supports 3.3 V |
| GPIO 3 | Right encoder A |
| GPIO 20 (RX) | Right encoder B |
| GPIO 4 | Left encoder A |
| GPIO 1 | Left encoder B |
| Common ground | ESP32 GND, L298N GND, MPU6050 GND, both encoder grounds and supply returns |
| Switched and fused motor supply | L298N motor supply `VS` or `+12V`; use the motor's rated voltage |
| Regulated 5 V | L298N logic `VSS`, often the `+5V` terminal with the regulator jumper removed |
| Left JGB37-520 motor leads | L298N OUT3 and OUT4 |
| Right JGB37-520 motor leads | L298N OUT1 and OUT2 |
| Regulated encoder supply | Encoder VCC on both motors, at the voltage specified for their encoder boards |

With motor power disconnected, move IN1 from GPIO 3 to GPIO 21, IN3 from GPIO 4 to GPIO 2, and IN4 from GPIO 1 to GPIO 8 before connecting the encoders. GPIO 21 carries ROM serial output during reset, so the enable pull-downs are required. Hold GPIO 2 and GPIO 8 high at reset with 10 kΩ pull-ups to 3.3 V. Check that the L298N module's direction inputs allow these pins to idle high, including when you enter the USB bootloader. Use the ESP32's USB port for upload and serial monitoring. [Espressif boot configuration](https://docs.espressif.com/projects/esptool/en/latest/esp32c3/advanced-topics/boot-mode-selection.html) · [ESP32-C3 hardware design checklist](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32c3/schematic-checklist.html)

Match the encoder connector to the pinout supplied with your motors. Check the A and B signal voltages before connecting them to the ESP32. Use a level shifter for 5 V push-pull outputs. For verified open-collector outputs, use pull-ups to 3.3 V and check that the encoder board has no pull-ups to a higher voltage. Keep the switched motor supply separate from encoder VCC. [ESP32-C3 datasheet](https://www.espressif.com/sites/default/files/documentation/esp32-c3_datasheet_en.pdf)

For modules with an onboard logic regulator, check the board markings before feeding the `+5V` terminal. Use one logic source. For external 5 V, remove the regulator-enable jumper, often labelled `5V-EN`, and verify that the terminal is now a logic input. This jumper is separate from ENA and ENB. Keep the ESP32 on USB. For PWM on the direction inputs, verify that the module has the fast flyback diodes shown in the ST application circuit. ST specifies a reverse recovery time of 200 ns or less. [ST L298 datasheet, pp. 8–9](https://www.st.com/resource/en/datasheet/l298.pdf#page=8)

Check the purchased JGB37-520 variant's rated voltage, gearbox ratio and stall current. For a 12 V motor use a 12 V motor supply. For a 6 V motor use a 6 V motor supply and provide the module with regulated 5 V logic power. Compare each motor's starting and stall demand with your module's current and thermal limits. Use a current-limited supply and physical motor cutoff during commissioning. The L298N's output stage drops voltage under load and dissipates the difference as heat. [JGB37-520 variants](https://polarparts.ca/products/jgb37-520-hall-encoder-gear-motor-with-wheel) · [ST L298 electrical and thermal limits](https://www.st.com/resource/en/datasheet/l298.pdf#page=3)

Set MPU6050 AD0 low for I²C address `0x68`. Verify SDA and SCL idle at 3.3 V. Add pull-ups to 3.3 V if the breakout lacks them. [MPU6050 register map](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf)

PWM defaults to 4 kHz on one direction input per motor. While driving, the enable stays high and the other direction input stays low. Between pulses both inputs are low, which brakes the motor and lets winding current recirculate. Both enables go low on disarm, emergency stop or tilt shutdown. Set each minimum duty to the measured duty that starts that motor on the bench. With a minimum configured, tiny commands leave the motor coasting. Above that range, the driver blends from the starting duty back to the normal duty curve. [Calibration and bench checks](bringup.md)

## Legacy Arduino Motor Shield Rev3

The separate L298P shield backend uses Arduino shield signals for PWM, direction and brake. Its ESP32 pins are GPIO 3/0/5 for left and GPIO 4/1/10 for right. The shield pairs are D3/D12/D9 and D11/D13/D8. Power the shield logic at 5 V and use non-inverting 5 V TTL-input buffers such as SN74AHCT125. Give the buffer inputs pull-downs and tie unused inputs to defined levels. Verify the shield's Vin Connect link before applying separate motor power. Optional sense outputs A0/A1 require scaled ADC1 inputs and calibration through the legacy pin map in `board.h`. [Arduino shield specifications](https://store.arduino.cc/products/arduino-motor-shield-rev3) · [Arduino shield schematic](https://docs.arduino.cc/resources/schematics/A000079-schematics.pdf) · [AHCT125 datasheet](https://www.ti.com/lit/ds/symlink/sn74ahct125.pdf)
