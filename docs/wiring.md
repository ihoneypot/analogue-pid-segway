# Wiring the ESP32, L298N and JGB37-520 motors

Use the GPIO numbers for your board and check the labels on the L298N module. Remove the **ENA** and **ENB** jumpers before attaching the ESP32 enable wires. Fit a 10 kΩ pull-down from each enable input to ground so the bridges stay disabled during reset. The L298N accepts the ESP32's 3.3 V control signals with its logic supply powered at 5 V. [DOIT DevKit V1 board reference](https://docs.platformio.org/en/latest/boards/espressif32/esp32doit-devkit-v1.html) · [WEMOS C3 Mini pinout](https://docs.wemos.cc/en/latest/c3/c3_mini_1_0_0.html) · [ST L298 datasheet, pp. 4–5](https://www.st.com/resource/en/datasheet/l298.pdf#page=4)

Connect the physical left motor to **OUT3 and OUT4** and the physical right motor to **OUT1 and OUT2**. Verify the motor and encoder inversion settings for each physical side before floor testing.

| Signal | DOIT ESP32 DevKit V1 | LOLIN C3 Mini |
| --- | --- | --- |
| L298N ENB, left enable | GPIO 4 | GPIO 10 |
| L298N IN3, left drive PWM | GPIO 32 | GPIO 2 |
| L298N IN4, left reverse PWM | GPIO 27 | GPIO 8 |
| L298N ENA, right enable | GPIO 23 | GPIO 5 |
| L298N IN1, right drive PWM | GPIO 18 | GPIO 21 (TX) |
| L298N IN2, right reverse PWM | GPIO 19 | GPIO 0 |
| Left encoder A | GPIO 13 | GPIO 4 |
| Left encoder B | GPIO 14 | GPIO 1 |
| Right encoder A | GPIO 16 | GPIO 3 |
| Right encoder B | GPIO 17 | GPIO 20 (RX) |
| MPU6050 SDA | GPIO 21 | GPIO 6 |
| MPU6050 SCL | GPIO 22 | GPIO 7 |

The DevKit column assumes the ESP32-WROOM-32 version with GPIO 16 and GPIO 17 exposed. Keep the motor supply disconnected while rewiring and flashing. Use the onboard USB-to-UART port. [ESP32-WROOM-32 datasheet](https://www.espressif.com/sites/default/files/documentation/esp32-wroom-32_datasheet_en.pdf)

Starting with firmware 0.1.16, move the DevKit's ENB wire and its 10 kΩ pull-down from GPIO 25 to GPIO 4, and move IN3 from GPIO 26 to GPIO 32. Flash the matching firmware before applying motor power.

| Supply | Connection |
| --- | --- |
| ESP32 3V3 | MPU6050 supply when the breakout supports 3.3 V |
| Common ground | ESP32 GND, L298N GND, MPU6050 GND, both encoder grounds and supply returns |
| Switched and fused motor supply | L298N motor supply `VS` or `+12V`; use the motor's rated voltage |
| Regulated 5 V | L298N logic `VSS`, often the `+5V` terminal with the regulator jumper removed |
| Regulated encoder supply | Encoder VCC on both motors, at the voltage specified for their encoder boards |

On the C3 Mini, GPIO 21 carries ROM serial output during reset, so the enable pull-downs are required. Hold GPIO 2 and GPIO 8 high at reset with 10 kΩ pull-ups to 3.3 V. Check that the L298N module's direction inputs allow these pins to idle high, including when you enter the USB bootloader. [ESP32-C3 boot configuration](https://docs.espressif.com/projects/esptool/en/latest/esp32c3/advanced-topics/boot-mode-selection.html)

Match the encoder connector to the pinout supplied with your motors. Check the A and B signal voltages before connecting them to the ESP32. Use a level shifter for 5 V push-pull outputs. For verified open-collector outputs, use pull-ups to 3.3 V and check that the encoder board has no pull-ups to a higher voltage. Keep the switched motor supply separate from encoder VCC.

For modules with an onboard logic regulator, check the board markings before feeding the `+5V` terminal. Use one logic source. For external 5 V, remove the regulator-enable jumper, often labelled `5V-EN`, and verify that the terminal is now a logic input. This jumper is separate from ENA and ENB. Keep the ESP32 on USB. For PWM on the direction inputs, verify that the module has the fast flyback diodes shown in the ST application circuit. ST specifies a reverse recovery time of 200 ns or less. [ST L298 datasheet, pp. 8–9](https://www.st.com/resource/en/datasheet/l298.pdf#page=8)

Check the purchased JGB37-520 variant's rated voltage, gearbox ratio and stall current. For a 12 V motor use a 12 V motor supply. For a 6 V motor use a 6 V motor supply and provide the module with regulated 5 V logic power. Compare each motor's starting and stall demand with your module's current and thermal limits. Use a current-limited supply and physical motor cutoff during commissioning. The L298N's output stage drops voltage under load and dissipates the difference as heat. [JGB37-520 variants](https://polarparts.ca/products/jgb37-520-hall-encoder-gear-motor-with-wheel) · [ST L298 electrical and thermal limits](https://www.st.com/resource/en/datasheet/l298.pdf#page=3)

Set MPU6050 AD0 low for I²C address `0x68`. Verify SDA and SCL idle at 3.3 V. Add pull-ups to 3.3 V if the breakout lacks them. [MPU6050 register map](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf)

PWM defaults to 4 kHz on one direction input per motor. While driving, the enable stays high and the other direction input stays low. Between pulses both inputs are low, which brakes the motor and lets winding current recirculate. Both enables go low on disarm, emergency stop or tilt shutdown. Set each minimum duty to the measured duty that starts that motor on the bench. With a minimum configured, tiny commands leave the motor coasting. On a small start or reversal the extra duty builds over the **Motor compensation ramp** interval (15 ms by default). Larger commands receive the normal compensated duty immediately. [Calibration and bench checks](bringup.md)

## DevKit pins for the analogue PID

| Purpose | DevKit V1 GPIO |
| --- | --- |
| Built-in DAC outputs | GPIO 25 and GPIO 26 |
| Suggested ADC1 input for the PID output | GPIO 34 |
| Other available ADC1 inputs | GPIO 33, GPIO 35, GPIO 36 (VP), and GPIO 39 (VN) |

Use ADC1 for measurements while Wi-Fi is active. Scale and bias the PID circuit's output to fit the calibrated ADC range before connecting it. [ESP32 DAC reference](https://docs.espressif.com/projects/esp-idf/en/v5.5.4/esp32/api-reference/peripherals/dac.html) · [ESP32 GPIO reference](https://docs.espressif.com/projects/esp-idf/en/v5.5.4/esp32/api-reference/peripherals/gpio.html)

## Legacy Arduino Motor Shield Rev3

The separate L298P shield backend uses Arduino shield signals for PWM, direction and brake. Its DevKit V1 pins are GPIO 4/32/27 for left and GPIO 23/18/19 for right. Its C3 pins are GPIO 3/0/5 for left and GPIO 4/1/10 for right. The shield pairs are D3/D12/D9 and D11/D13/D8. Power the shield logic at 5 V and use non-inverting 5 V TTL-input buffers such as SN74AHCT125. Give the buffer inputs pull-downs and tie unused inputs to defined levels. Verify the shield's Vin Connect link before applying separate motor power. Optional sense outputs A0/A1 require scaled ADC1 inputs and calibration through the legacy pin map in `board.h`. [Arduino shield specifications](https://store.arduino.cc/products/arduino-motor-shield-rev3) · [Arduino shield schematic](https://docs.arduino.cc/resources/schematics/A000079-schematics.pdf) · [AHCT125 datasheet](https://www.ti.com/lit/ds/symlink/sn74ahct125.pdf)
