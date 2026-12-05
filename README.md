# PICO_TA612C_CH340

SCPI interface for the **TASI TA612C** 4-channel thermocouple thermometer, built on an
RP2040 board (Raspberry Pi Pico or Waveshare RP2040-Zero).

The thermometer has a USB port with a CH340 USB-UART bridge inside and speaks a simple
binary protocol. The RP2040 acts as a **USB host** for the thermometer (PIO-USB on two GPIOs)
and presents itself to the PC as a USB CDC serial port that understands **SCPI** text
commands. The instrument is not modified in any way.

## Features

- Real-time readings of all four channels (`MEAS?`)
- Download of the instrument's offline log (up to 5000 records) as CSV lines
- Automatic periodic output with a configurable period, saved to flash
- Raw dump of the last log download (hex), useful for protocol debugging
- Transparent bridge mode: the original manufacturer software works through the Pico
- WS2812 status LED (RP2040-Zero on-board LED)
- Optional 3D-printable enclosure (OpenSCAD)

## Hardware

| RP2040 pin | Connect to                         |
|------------|------------------------------------|
| GP11       | USB-A receptacle D+ via 27 Ω       |
| GP10       | USB-A receptacle D- via 27 Ω       |
| VBUS (5 V) | USB-A VBUS                         |
| GND        | USB-A GND                          |

Series resistors of 22 to 33 Ω are fine. D- must be on the pin directly below D+
(`PIN_USB_HOST_DP` in the sketch, `PIO_USB_PINOUT_DMDP` ordering).
The thermometer is powered from VBUS, so the Pico must be powered from the PC USB port.

The status LED is the WS2812 on GP16 of the RP2040-Zero. On a plain Pico, set
`LED_ENABLED` to 0 or connect a WS2812 to GP16.

## Building

Arduino IDE with the **arduino-pico** core (Earle Philhower).

Tools menu settings:

- Board: Raspberry Pi Pico or Waveshare RP2040 Zero
- USB Stack: **Adafruit TinyUSB**
- CPU Speed: **120 MHz** (or 240 MHz), required by PIO-USB

Libraries:

- **Adafruit TinyUSB Library**: bundled with the arduino-pico core, do not install a second copy
- **Pico PIO USB** (sekigon-gonnoc), from the Library Manager
- **Bit_SCPI_parser**: included in this repository under `libraries/`.
  Copy the `libraries/Bit_SCPI_parser` folder into your Arduino sketchbook `libraries` folder.
  It is a small fork of the [Vrekrer SCPI parser](https://github.com/Vrekrer/Vrekrer_scpi_parser)
  that accepts any combination of CR and LF as a line terminator.

## SCPI commands

Any combination of CR and LF terminates a command. `*HLP?` prints this list on the device.

| Command                         | Description                                                  |
|---------------------------------|--------------------------------------------------------------|
| `*IDN?`                         | Identification, including instrument firmware version         |
| `*HLP?`                         | List of supported commands                                   |
| `MEASure[:TEMPerature]? [ch]`   | All 4 channels comma separated, or one channel 1..4          |
| `READ? [ch]`, `FETCh? [ch]`     | Same as `MEASure?`                                           |
| `SYSTem:CONNected?`             | 1 = fresh data from the instrument, 0 = not                  |
| `SYSTem:ERRor?`                 | Last error, then `0,"No error"`                              |
| `DATA:DOWNload`                 | Start download of the logged records into Pico RAM           |
| `DATA:DOWNload?`                | Download, wait until finished and print all records          |
| `DATA:STATe?`                   | `IDLE`, `BUSY`, `DONE` or `ERROR`                            |
| `DATA:COUNt?`                   | Number of records from the last download                     |
| `DATA:READ? [start[,count]]`    | Records as lines `n,ch1,ch2,ch3,ch4` (1-based)               |
| `DATA:RAW?`                     | Raw bytes of the last download as hex, 16 bytes per line     |
| `AUTO:PERiod <ms>`              | Automatic output every `<ms>` (100..3600000), 0 = off       |
| `AUTO:PERiod?`                  | Current automatic output period                              |
| `SYSTem:SAVe`                   | Save settings to flash (loaded at power-up)                  |
| `SYSTem:PRESet`                 | Restore default settings (not saved until `SYSTem:SAVe`)     |
| `SYSTem:BRIDge`                 | Transparent mode PC <-> instrument                           |
| `SYSTem:DTR <0\|1>`             | 1 = send to the PC only with DTR set (default), 0 = also without DTR |
| `SYSTem:DTR?`                   | Current DTR setting                                          |
| `SYSTem:RECovery?`              | Recovery steps since power-up: `soft,hard,uptime_s`          |

Leave bridge mode like a modem: 1 s pause, `+++`, 1 s pause. The Pico answers `SCPI`.

The USB CDC port sends nothing while the PC program keeps DTR off (TinyUSB behaviour).
Terminals and the Arduino IDE set DTR. For programs that never set it, use
`SYSTem:DTR 0` and `SYSTem:SAVe`; lines written while no program reads the port are
partly dropped, so a few stale lines may arrive right after the port is opened.

Link recovery: when no valid frame comes from the instrument for 5 s, the Pico configures
the CH340 again (twice), then re-enumerates the instrument as if it were replugged.
Without any device mounted, enumeration is retried every 10 s.

An open thermocouple or stale data is reported as `9.91E+37` (SCPI "not a number").
Real-time values are not updated while a log download is running.

Example:

```
MEAS?
23.4,23.2,23.6,23.8
DATA:DOWN?
1,23.8,23.5,23.4,23.3
2,23.9,9.91E+37,23.4,23.3
...
```

## Status LED

Highest priority first:

| LED                | Meaning                                              |
|--------------------|------------------------------------------------------|
| Red flash          | Error (SCPI error, bad frame, download failed)       |
| Pulsing blue       | Log download running                                 |
| Dim cyan           | Bridge mode (flashes still show traffic)             |
| Yellow flash       | SCPI command received from the PC                    |
| Blue flash         | Valid frame received from the instrument             |
| Dim green          | Instrument connected, data fresh                     |
| Dim orange         | Instrument connected, no fresh data                  |
| Blinking red       | No instrument on the USB host port                   |

## Protocol notes

Observed on a TA612C with firmware 3.50:

- Serial 9600 8N1 through the CH340
- Request frame `AA 55 CMD LEN [data] SUM`, response frame `55 AA CMD LEN DATA SUM`
- `LEN` counts CMD + LEN + DATA + SUM, so the whole frame is `LEN + 2` bytes
- `SUM` is the low byte of the sum of all preceding bytes
- `0x00` stop and identification (model `0x0264`, firmware x100)
- `0x01` real-time readings, one reply per request: 4 x int16 little endian, 0.1 °C
- `0x02` logged data: 7 records per frame, the last frame is shorter;
  there is no header, no end marker and no timestamp, the end is detected by line silence
- Open thermocouple reads 28000 (0x6D60); a channel offset set in the instrument
  is not applied to this value
- The log memory is a ring buffer of 5000 records. It is not cleared by starting a new
  logging run and cannot be cleared over the protocol; clear it on the instrument itself.

## Enclosure

`case/PICO_TA612C_case.scad` is a two-part OpenSCAD enclosure for the RP2040-Zero and a
THT USB-A receptacle lying flat, with 45° chamfers for easy printing and a 2 mm hole above
the status LED. Ready-to-print STL files of both parts are in the `case` folder.
Measure your parts and adjust the parameters marked `(measure!)` before printing.

## Files

| File                     | Content                                                   |
|--------------------------|-----------------------------------------------------------|
| `PICO_TA612C_CH340.ino`  | Main sketch                                               |
| `ta612c.h`               | TA612C frame builder and parser                           |
| `status_led.h`           | Minimal WS2812 driver (bit-banged from RAM)               |
| `ta612.log`, `ta612_2.log` | Raw captures of log downloads from a real instrument    |
| `case/`                  | Enclosure                                                 |
| `libraries/`             | Bit_SCPI_parser library                                   |

## Disclaimer

Not affiliated with or endorsed by TASI. The protocol description is based on observation
of a single instrument. Use at your own risk.

## License

MIT, see [LICENSE](LICENSE). The bundled Bit_SCPI_parser keeps its own MIT license
(Copyright (c) 2018 Diego González Chávez).
