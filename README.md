# NRXUSB - S-FHSS receiver as a PC USB joystick

NRXUSB turns a Futaba S-FHSS transmitter into a USB joystick for a PC
(flight simulators etc.). It is a small board with a USB-A plug and a
CH32X035F8U6 (WCH, RISC-V, USB full-speed) that carries an NRX01 radio module
(TI CC2500). The PC sees a standard USB HID joystick, so no driver is needed.

**Receive only.** The CC2500 is never switched to transmit.

## USB HID

- 8 axes (0..4096, the same values and axes as the Futaba WSC-1; 1520 us = 2048, larger us gives a smaller value): X = CH1, Y = CH2, Z = CH3, Rx = CH4, Ry = CH5, Rz = CH6, Dial = CH7, Slider = CH8
- 8 buttons: 1..4 = CH5..CH8 above 1700 us, 5..8 = CH5..CH8 below 1340 us
- USB ID: 1A86:FE10 for now. 1209:4E52 has been requested at pid.codes ([pull request](https://github.com/pidcodes/pidcodes.github.com/pull/1464)); the firmware will move to it once it is assigned.

## Contents

| Folder | What | License |
|---|---|---|
| `firmware/` | Firmware for the CH32X035F8U6 (PlatformIO + ch32fun) | Apache-2.0 |
| `hardware/` | KiCad 10 schematic, PCB, footprints, Gerber, parts list | CERN-OHL-S-2.0 |

## Build and write the firmware

```
cd firmware
pio run
pio run -t upload                 # WCH-LinkE on J3 (1 GND, 2 3V3, 3 SWDIO, 4 SWCLK)
pio run -e nrxusb_isp -t upload   # over USB: short JP1 (BOOT) while plugging in
```

## Binding

The first S-FHSS transmitter heard is bound. To bind again, hold the BIND
button while plugging in, or hold it for 1 s while running.

## Credits

The S-FHSS protocol code is based on [rcstick-f](https://github.com/opiopan/rcstick-f)
by opiopan (Apache-2.0). USB uses [ch32fun](https://github.com/cnlohr/ch32fun).

## License

Firmware: Apache License 2.0 (`firmware/LICENSE`).
Hardware: CERN Open Hardware Licence Version 2 - Strongly Reciprocal (`hardware/LICENSE`).
See `LICENSE` for the summary.

Designed in Japan by Nishiyan Kobo.
