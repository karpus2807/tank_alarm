# ESP32 Tank Fill Alarm

Rooftop tank gauge and alarm. The tank board measures the water. The alarm board shows it and sounds the buzzer. Setup is a web page on each board.

## Hardware

| Node | Board | What is connected |
|------|--------|-------------------|
| Tank | ESP32-S3 | JSN-SR04T on the lid, pipe level sensor, W5500 |
| Alarm | ESP32 DevKit V1 | 1.3" SH1106 OLED, active-low buzzer, relay, touch mute, W5500 |

Power both boards from USB. The LAN cable goes into the W5500, not the ESP USB port.

Wiring: [docs/WIRING-PRINT.md](docs/WIRING-PRINT.md), [docs/connections.md](docs/connections.md), [docs/pin-table.md](docs/pin-table.md).  
HTTP API: [docs/api.md](docs/api.md).

## How they connect

Each board keeps its own hotspot up:

| Device | Hotspot | Page |
|--------|---------|------|
| Tank | `tank` | `http://192.168.4.1:5005` |
| Alarm | `alarm` | `http://192.168.5.1:5005` |

Use `http` and port **5005**. Port 80 is closed. The hotspot password is `LINK_PASS` in `firmware/shared/app_config.h`.

Save a mode on the page and the board reboots into it.

| Tank mode | Data path |
|-----------|-----------|
| Home Wi-Fi | Tank joins the saved network and sends status there |
| LAN | W5500 DHCP, then `192.168.50.50` if DHCP does not answer in 30 seconds |
| Hotspot | Alarm joins `tank` |

The alarm page is LAN or Wi-Fi only. A wrong Wi-Fi password does not close the hotspot. The hotspot is only for setup. It does not share LAN or Wi-Fi internet.

Level packets are UDP JSON on port **5005**. The alarm beeps from the tank percent. It stays quiet while the tank marks the reading unsteady.

## Firmware

```bash
cd firmware/tank-node
pio run -t upload

cd firmware/alarm-node
pio run -t upload
```

Tank upload port is `/dev/ttyACM0`. Alarm upload port is `/dev/ttyUSB0`.

Each page can flash its own application image with **Firmware update**. Those files are `tank-firmware.bin` and `alarm-firmware.bin` in the project folder. They are not full flash dumps. The first alarm image that adds this page still has to be written over USB, because it also changes the flash layout.

## Level

The ultrasonic sensor faces the water from the lid. A higher level is a shorter distance. Percent is `(empty − distance) / (empty − full) × 100`. This tank is **100 cm** deep with the sensor on the lid. Water never drops below the outlet 10 cm off the bottom, so **empty is 90 cm** from the sensor. It never rises above the level sensor 20 cm under the lid, so **full is 20 cm**. 20 cm shows 100% and 90 cm shows 0%. Firmware `tank-2026.12.05-fix2` sets 90/20 by default and replaces the old wrong 80/20.5 (or 140/25) once at boot. While the level sensor reads dry, echoes nearer than 25 cm are ignored, because the JSN-SR04T blind zone is about 25 cm and this tank gives a false 22.5 cm echo. The level sensor on GPIO4 is wet or dry only. When it reads wet, the percent is shown as 100 and the buzzer stays on until touch mute. The ultrasonic distance is still shown beside that.

Default beeps, edited on the tank page: 10% two short beeps five times, 80% two short beeps once, 90% three short beeps once, 95% a long beep until mute, and a solid beep while the level sensor is wet. Hold the alarm touch sensor for 2 seconds to mute or unmute.
