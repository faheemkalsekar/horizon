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
| Buzzer (optional) | + | 3 |

Connect the grounds. BOOT shares GPIO 9 with the display chip select.

On macOS, connect the board with a USB data cable and run `./flash.sh` with Arduino CLI, the Espressif ESP32 core, and Python 3 installed. For a compile without uploading, run:

```sh
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc horizon
```

Hold the board level at startup. Tap BOOT for the aircraft menu, tap to move through options, and hold to select. In flight, tap to cycle cameras and hold to pause. Every aircraft has its own flight deck: cycle to Cockpit to fly from the captain's seat.

**Long haul** (mode menu) crosses the sea to another country in 10-15 minutes. Take off, and with AUTOPILOT set to AUTO HOLD in the pause menu, keep the board level and the autopilot climbs, cruises and descends (with it OFF you fly the whole way yourself); tilt to take over, and fly the landing yourself.

Each country has its own weather, so you can leave in sunshine and land in rain or a crosswind. ATC warns of chop over the sea, and cloud decks are thick enough to climb through. At night, towns light up below you.

Passengers board before pushback, and turbulence and hard landings cost comfort. At the stand, a flight report shows the route, time, passengers, landing rate, fuel used and comfort, with up to three stars.

In the pause menu, SKIP TAXI jumps from the stand to the runway, or from the runway to the stand. In the 5 KM map mode a purple line shows the route to the airport you are heading for, in every mode.

**Real places** (LOCATION in flight setup): besides the six landscapes you can fly from Sydney, Singapore, Kuala Lumpur and San Francisco. Each has a hand-laid coastline, real airport names and landmarks: the Harbour Bridge and Opera House, Marina Bay Sands and the Flyer, the Petronas Towers and KL Tower, the Golden Gate and Bay Bridge. Distances are squeezed to fit the map and every runway still runs north-south. They work in route, freeplay, landing practice and long haul (so you can fly Sydney to Singapore); missions always use the classic map. `tools/places.cpp` draws a map of each place and checks that airports are dry and bridges span water.

**Aerobatics**: pitch is no longer limited in flight, so every fixed-wing aircraft can loop, roll off the top of a half loop or pull through a split-S (keep the board tilted back to hold the pull). The chase camera follows over the top instead of snapping round. The AEROBATICS mission has a fifth figure, LOOP, and is scored out of 500. `tools/aero.cpp` flies the figures in every aircraft and checks nothing jumps at vertical.

**Sound** (optional): wire a passive piezo buzzer between GPIO 3 and ground. You get a stall warning, a clunk as the gear locks, one, two and three beeps at 50, 30 and 10 feet on the way down, touchdown and crash sounds, a chirp for each radio call, a two-tone master warning during emergencies, and clicks in the menus. SOUND in the pause menu turns it off. Without a buzzer nothing changes.

**Emergencies** (EMERG in the mode menu) happen in freeplay and long haul: engine fire, stuck gear, dead instruments, lost hydraulics (no flaps until you lower them on the alternate system, so land faster), lost cabin pressure (masks on and descend below 10,000 ft before the crew passes out) or a bird strike just after takeoff (shut the engine down before it catches fire). On a long haul, a failure early in the climb turns you back: ATC clears a 3,000 ft circuit and you land where you took off, then fly the crossing again. You get at most one failure per trip. Hold BOOT to reach the control that deals with it, then hold again to use it.

The `case/` directory contains the printable enclosure and its generator. The `tools/` directory contains the desktop renderer and clock sync script.
