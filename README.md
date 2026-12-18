# Horizon

Horizon is an artificial horizon and tilt-controlled flight simulator for the ESP32-C3 SuperMini. It uses an MPU6050 and a 320 x 240 ST7789 display in landscape orientation.

| Device | Signal | ESP32-C3 GPIO |
| --- | --- | --- |
| ST7789 | SCL / SCK | 5 |
| ST7789 | SDA / MOSI | 6 |
| ST7789 | RST | 7 |
| ST7789 | DC | 8 |
| ST7789 | CS | 9 |
| ST7789 | BL | 10 |
| MPU6050 | SDA | 20 |
| MPU6050 | SCL | 21 |

Connect the grounds. BOOT shares GPIO 9 with the display chip select.

On macOS, connect the board with a USB data cable and run `./flash.sh` with Arduino CLI, the Espressif ESP32 core, and Python 3 installed. For a compile without uploading, run:

```sh
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc horizon
```

Hold the board level at startup. Tap BOOT for the aircraft menu, tap to move through options, and hold to select. In flight, tap to cycle cameras and hold to pause. Every aircraft has its own flight deck: cycle to Cockpit to fly from the captain's seat.

**Long haul** (mode menu) crosses the sea to another country in 10-15 minutes. Take off, keep the board level and the autopilot climbs, cruises and descends; tilt to take over, and fly the landing yourself.

In the pause menu, SKIP TAXI jumps from the stand to the runway, or from the runway to the stand. In the 5 KM map mode a purple line shows the route to the airport you are heading for, in every mode.

**Emergencies** (EMERG in the mode menu) happen in freeplay and long haul: engine fire, stuck gear or dead instruments. Hold BOOT to reach the control that deals with it, then hold again to use it.

The `case/` directory contains the printable enclosure and its generator. The `tools/` directory contains the desktop renderer and clock sync script.
