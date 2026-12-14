## Build your adapter

This adapter is designed to work with a D1 Mini (ESP8266).

It uses:

- an **MCP4725** DAC (I²C, address `0x60`) to simulate the resistance of the stove room temperature sensor (thermistor)
- a **DS18B20** temperature sensor (1-Wire, on `D4`) used when no Home Automation temperature is available

### Schematic

All files are inside `schematic` subfolder and has been designed with KiCad (free and open source)

![WPalaSensor schematic](img/schematic.png)

### PCB

<img src="img/pcb-top.png" alt="WPalaSensor PCB Top"><img src="img/pcb-bottom.png" alt="WPalaSensor PCB Bottom">

*We produced a small batch of this adapter for test/debugging and our personal use.*
*If you are interested, please PM.*

### Box

Box project (Fusion 360 & STL) can be found into `box` folder

![WPalaSensor box](img/box.png)

### Firmware

Source code can be compiled using VSCode/PlatformIO and flashed onto a D1 Mini
Or
Download latest release in [Release section](https://github.com/Domochip/WPalaSensor/releases)
