# Arduino LED Control.
![Screenshot of app](./doc/screenshot.png)

This is an LED control sketch targetted for ESP32 hardware. It controls TLC5947 and 59711 LED controllers via separate SPI interfaces, reads inputs from DS18B20 temperature sensors and TSL2591 light sensors. The design also acts like a Distributed Display Protocol (DDP) display, and can either control the LEDs based on the DDP as an input, directly control the LEDs from DDP data.

Designed to allow a flexible way for a user to control LED lights including dynamic light effects for RGB or individual outputs.

## Installation

Open the code in the Arduino IDE and upload to an ESP32 device.

Open the Serial monitor as 115200 baud and follow the prompts to provide a wireless SSID, password, and a password for the web interface.

Wire the microcontroller to LED drivers and applicable sensors using the pin definitions found in the INO and LEDControl.cpp.


## Usage
- In a browser, go to the device's address.
- Browse to the Setup page and configure the hardware that you have connected.
- Browse to the Input page to configure Look Up Tables baseed on the Sensor/DDP inputs.
- Browse to the Configuration page to control the output to your LED hardware.
