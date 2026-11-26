# bi_serial_comunication

The bicopter flight controllers of the SAAR thrust modules, with the radio receiver read by a separate
**ESP32-WROOM-32U** board that sends the stick values to every flight controller, each over its own UART.

| Unit | Flight controller | Build (in esp32s3_supermini/) | WiFi tuning network |
|---|---|---|---|
| 1 | ESP32-S3 SuperMini (S3FH4R2) | `pio run -e supermini` | `BiCopter-1`, channel 6 |
| 2 | ESP32 DevKit (ESP32-WROOM-32) | `pio run -e devkit2` | `BiCopter-2`, channel 11 |

All units run the same firmware and tuning. What differs per unit (pins, status LED, how the IMU is mounted,
WiFi name and channel) is one block at the top of
[esp32s3_supermini/include/Config.hpp](esp32s3_supermini/include/Config.hpp), chosen by `-DBICOPTER_UNIT=n`.
A further unit is a new block there plus a new environment in its platformio.ini.

This folder is a self-contained copy of the firmware in the repository root, so the original PowerFeather
flight build is not affected. Flight logic, gains, filters, console and web tuning page are the same; only the
pins and the receiver input are different.

```
                                     ┌─ UART0 TX (GPIO1)  ──> unit 1: ESP32-S3 SuperMini ──> 2 ESC, 2 servos, MPU6050
FS-iA6B ──4 x PWM──> ESP32-WROOM-32U ┤
                     (rc bridge)     └─ UART2 TX (GPIO17) ──> unit 2: ESP32 DevKit       ──> 2 ESC, 2 servos, MPU6050
```

Each unit has its own link wire. Both carry the same frames for now, so the same sticks drive both units; the
separate UARTs keep a fault on one wire from affecting the other and leave room to send each unit its own
commands later. UART1 of the bridge is still free for a third unit.

| Folder | Contents |
|---|---|
| [esp32s3_supermini/](esp32s3_supermini/) | flight controller firmware for every unit (PlatformIO), receiver input replaced by `SerialRcInput` |
| [esp32_wroom_rc_bridge/](esp32_wroom_rc_bridge/) | receiver bridge (ESP32-WROOM-32U): measures CH1-CH4 with hardware capture and sends them every 10 ms |
| [powerfeather_rc_bridge/](powerfeather_rc_bridge/) | the earlier receiver bridge on an ESP32-S3 PowerFeather, same frame, kept for reference |
| [common/RcLink/](common/RcLink/) | the frame format, one header used by both projects |

## Wiring

**Unit 1: ESP32-S3 SuperMini (flight controller)**

| Signal | GPIO |
|---|---|
| ESC left / right | 5 / 6 |
| Servo left / right | 3 / 4 |
| MPU6050 SDA / SCL | 8 / 9 (sensor on 3V3 and GND) |
| Link input (from WROOM-32U TX, GPIO1) | 44, marked RX (`PIN_LINK_RX` in Config.hpp) |
| Status LED | 48, on-board RGB LED |

**Unit 2: ESP32 DevKit (flight controller)**

| Signal | GPIO |
|---|---|
| ESC left / right | 19 / 18 |
| Servo left / right | 16 / 17 |
| MPU6050 SDA / SCL | 21 / 22 (sensor on 3V3 and GND) |
| Link input (from bridge link 2, GPIO17) | 3, the pin marked RXD |
| Status LED | 2, on-board blue LED (slow blink = disarmed, solid = armed, fast = failsafe) |

GPIO6-11 of the DevKit are its flash, which is why its pins differ from the SuperMini's. Avoid GPIO0, 2, 5, 12
and 15 for anything that is driven at power-on (boot strapping pins). Both units have the IMU turned 90 degrees
(X arrow to the right motor), measured with the tilt test: `IMU_AXIS_MAP = {{1, 0, 2}, {+1, -1, +1}}`.

Unit 2 takes the link on RXD (GPIO3), the input of its USB console. Because of that:

- typed console commands are switched off on unit 2 (bridge frames would otherwise be read as commands); the
  console still prints, and calibration and gains go through the web page `BiCopter-2`;
- uploads to unit 2 also come in on RXD, so the bridge must be quiet while flashing it: hold the bridge in its
  boot loader with `esptool --port <bridge COM> --after no-reset chip_id`, then press its EN (or replug it)
  afterwards, or unplug link 2 while flashing.

Unit 2's servo/ESC outputs use the ESP32's MCPWM peripheral instead of LEDC: on the classic ESP32 an LEDC
write blocked for up to 20 ms and the 500 Hz loop dropped to 50-340 Hz (see lib/PwmOutput).

**ESP32-WROOM-32U (receiver bridge)**

| Signal | GPIO |
|---|---|
| Receiver CH1 (roll), CH2 (pitch), CH3 (throttle), CH4 (yaw) | 33, 32, 35, 34 |
| Link 1 to unit 1 (SuperMini GPIO44, marked RX) | 1, the pin marked TX (UART0, shared with the USB console) |
| Link 2 to unit 2 (DevKit `PIN_LINK_RX`) | 17, UART2 TX |
| Status LED | 2, the blue on-board LED on most dev boards |

The pins are set at the top of [esp32_wroom_rc_bridge/src/main.cpp](esp32_wroom_rc_bridge/src/main.cpp). Any
other free I/O pins work for the channels, but avoid GPIO0, 2, 5, 12 and 15 (boot strapping pins: a receiver
driving them can stop the board from booting) and GPIO6-11 (flash). GPIO34 and 35 are
input only with no internal pull-down: with the receiver unplugged they float, which only shows as `LOST`; a 10k
resistor to GND on each gives a clean idle level. The WROOM-32U has a u.FL connector instead of a PCB antenna; the bridge
does not use WiFi, so it runs without an antenna.

Connect the grounds of both boards, the receiver, the ESCs and the servo supply. Both boards use 3.3 V logic,
so the link wire connects directly: **WROOM-32U pin marked TX (GPIO1) to SuperMini pin marked RX (GPIO44)**.
The WROOM board has only this one TX pin. It is UART0, which also carries the USB console, so the bridge has two
builds: `esp32_wroom` (the default) sends only frames on it, and `esp32_wroom_console` prints the four channels as
text for bench checks and sends no frames. At reset the ESP32's boot ROM prints a few lines on TX; the flight
controller ignores them (no sync bytes) and the link is up about 0.5 s after power-on. Neither chip has 5 V tolerant inputs; the FS-iA6B outputs 3.3 V
signals even when powered from 5 V. The receiver can be powered from the WROOM board's 5V (VIN) pin while it is
on USB, or from the UBEC in flight. Do not power the servos from either board; use the UBEC as before.

## Link protocol

A 13-byte frame every 10 ms (100 Hz), 115200 baud, 8N1:

```
0xA5 0x5A | flags | seq | CH1 | CH2 | CH3 | CH4 | CRC-8
                          (each channel: pulse width in µs, uint16 little endian)
```

- `flags` bit 0 is set when the bridge lost the receiver (no pulses for 100 ms).
- `seq` counts frames, so the flight controller can count lost frames.
- The CRC-8 (polynomial 0x07) covers `flags` to `CH4`. Frames that fail the CRC are dropped.

The SuperMini goes to failsafe (motors off) when no valid frame arrives for 100 ms, or when a frame carries the
"receiver lost" flag. The receiver failsafe on the FS-i6 must still be set, as in
[../docs/SETUP_AND_TUNING.md](../docs/SETUP_AND_TUNING.md), because the FS-iA6B keeps pulsing after the radio
link drops.

## Build and flash

ESP32-WROOM-32U (receiver bridge; if the upload stops at `Connecting...`, hold BOOT until it starts):

```bash
cd esp32_wroom_rc_bridge
pio run -t upload                          # flight build: frames on TX, no text on the console

pio run -e esp32_wroom_console -t upload   # bench check: prints CH1-CH4; no frames on link 1, link 2 keeps sending
pio device monitor
```

Flight controllers (if the upload does not start, hold BOOT, press RST, release BOOT). With more than one board
on USB, name the port:

```bash
cd esp32s3_supermini
pio run -e supermini -t upload --upload-port COMx   # unit 1
pio run -e devkit2 -t upload --upload-port COMy     # unit 2
pio device monitor -p COMx        # 'h' for help, 's' status, 'r' sticks
```

## First checks, propellers off

1. **Receiver.** With the `esp32_wroom_console` build, each stick on the WROOM-32U's console moves only its own
   channel, about 1000-2000 µs, and the line ends with `ok`. Flash the default build again afterwards. `LOST` means no pulses: check the signal wires on GPIO33, 32, 35, 34 and the
   receiver GND.
2. **Link.** On the SuperMini, `s` switches the status line on. It shows `rx ok (N frames, 0 bad)`, and the
   frame count rises by about 100 per second. `rx LOST` with 0 frames means no data: check WROOM-32U TX (GPIO1)
   to SuperMini RX (GPIO44) and the common GND. Bytes counted but 0 frames and 0 bad means text, not frames, is
   arriving: the bridge is running the console build. A rising `bad` count points to noise or a wrong baud rate.
3. **Sticks.** `r` on the SuperMini prints the four channels. Each stick must move only its own channel, in the
   directions given in [../docs/SETUP_AND_TUNING.md](../docs/SETUP_AND_TUNING.md).
4. **Failsafe.** Disarmed, unplugging the UART wire shows `rx LOST` and arming is refused. Armed (propellers
   off), unplugging it or switching off the transmitter with its failsafe set stops the motors within 0.1 s:
   the status shows `FAILSAFE` and the LED blinks blue. Throttle low with the link back returns to disarmed.
5. **Sensor, servos and motors:** the same bench checks as for the original model (Appendix B of the report).

**LED colours (SuperMini):** green, slow blink = disarmed; red, solid = armed; blue, fast blink = failsafe (no
link or receiver lost); white, very fast = fault or gyro calibration. **WROOM-32U (GPIO2):** slow blink =
receiver ok, fast blink = receiver lost.

## Notes

- The SuperMini has 4 MB flash; the firmware uses about 88 % of its 1.25 MB application partition.
- The MPU6050 module on this build answers with `WHO_AM_I 0x70` (an MPU6500-type chip); the firmware accepts it.
- The link uses the SuperMini's pin marked RX (GPIO44). Its pin marked TX (GPIO43) sends boot messages after
  reset, so it should not be used as the link input unless it has to be (`PIN_LINK_RX = 43`).
