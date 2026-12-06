# bi_serial_comunication

The bicopter flight controllers of the SAAR thrust modules, with the radio receiver read by a separate
**ESP32-WROOM-32U** board that sends the stick values to every flight controller over a shared **CAN bus**.

| Unit | Flight controller | Build (in module_c3/) | WiFi tuning network |
|---|---|---|---|
| 1 | ESP32-C3 SuperMini (ESP32-S3 SuperMini until 1 Dec 2026) | `pio run -e supermini` | `BiCopter-1`, channel 6 |
| 2 | ESP32-C3 SuperMini, wired like unit 1 (in use) | `pio run -e supermini2` | `BiCopter-2`, channel 11 |
| 2 | or ESP32 DevKit (ESP32-WROOM-32) | `pio run -e devkit2` | `BiCopter-2`, channel 11 |

All units run the same firmware and tuning. What differs per unit (pins, status LED, how the IMU is mounted,
WiFi name and channel) is one block at the top of
[module_c3/include/Config.hpp](module_c3/include/Config.hpp), chosen by `-DBICOPTER_UNIT=n`.
A further unit is a new block there plus a new environment in its platformio.ini.

This folder is a self-contained copy of the firmware in the repository root, so the original PowerFeather
flight build is not affected. Flight logic, gains, filters, console and web tuning page are the same; only the
pins and the receiver input are different.

```
FS-iA6B ──4 x PWM──> ESP32-WROOM-32U ──MCP2551──┐
                     (bridge, CAN master)        │  CAN bus, 250 kbit/s, 120 Ω at both ends
                                                 ├──MCP2551──> unit 1: ESP32-C3 SuperMini ──> 2 ESC, 2 servos, MPU6050
                                                 └──MCP2551──> unit 2: ESP32 DevKit       ──> 2 ESC, 2 servos, MPU6050
```

Every unit hangs on the same two wires (CANH, CANL). The CAN controller in each ESP32 checks, acknowledges and
retransmits frames by itself, and a unit added to the chain is one more transceiver on the bus. The bridge works in
one of two modes (see [Chain mode](#chain-mode-joined-modules)):

- **single**: every unit receives the same stick frame and flies itself as a bicopter;
- **chain**: the units are joined into one body; the bridge is the master and each unit is a thrust module that
  only holds its own roll on its swivel ("actuator mode").

Until Dec 2026 each unit had its own UART wire from the bridge; the bench test of the bus is in
[can_test/](can_test/).

| Folder | Contents |
|---|---|
| [module_c3/](module_c3/) | flight controller firmware for every thrust module (ESP32-C3 SuperMini, PlatformIO); `CanLink` takes RC frames or chain setpoints off the bus |
| [bridge_s3/](bridge_s3/) | receiver bridge and chain master (ESP32-S3 SuperMini, env `s3_supermini`; env `esp32_wroom` builds the older WROOM-32U bridge): measures CH1-CH6 with hardware capture; single mode sends them every 10 ms, chain mode runs `lib/ChainMaster` |
| [common/RcLink/](common/RcLink/) | the RC frame (CAN and the older UART form), one header used by every project |
| [common/ChainLink/](common/ChainLink/) | the chain setpoint and telemetry frames between master and modules |
| [common/CanBus/](common/CanBus/) | CAN controller setup and bus-off recovery, shared by the bridge and the flight controllers |
| [common/Pid/](common/Pid/), [common/Pt1Filter/](common/Pt1Filter/) | the rate PID and low pass used by the modules and the master |
| [can_test/](can_test/) | CAN bench test: wiring test, self-test, two-node exchange at 10 or 500 Hz |
| [powerfeather_rc_bridge/](powerfeather_rc_bridge/) | the earlier receiver bridge on an ESP32-S3 PowerFeather (UART frame), kept for reference |

## Wiring

**CAN transceiver (MCP2551 module), one per board**

| MCP2551 pin | Connect to |
|---|---|
| VDD | 5 V (the board's 5V pin on USB, the UBEC in flight). It does not work on 3.3 V |
| VSS | GND |
| TXD (1) | the board's CAN TX pin (3.3 V drive works in practice, though the datasheet asks for 3.5 V) |
| RXD (4) | the board's CAN RX pin **through a divider**: 10k from RXD to the pin, 20k from the pin to GND (RXD is a 5 V output) |
| Rs (8, "S") | straight to GND (high-speed mode). Left floating, the receiver works but the driver does not |
| CANH / CANL | the bus: CANH to CANH, CANL to CANL on every board |

Put a 120 Ω resistor between CANH and CANL at the two ends of the bus (these modules have none fitted) and connect
every board's GND. If one node misbehaves it can block the whole bus: run the `p` pin test of
[can_test/](can_test/) on each board alone, and check CANH and CANL for shorts to GND.

**Units 1 (front) and 2 (rear): ESP32-C3 SuperMini (flight controllers, same wiring)**

| Signal | GPIO |
|---|---|
| ESC (thruster) left / right | 6 / 2 |
| Servo left / right | 5 / 1 (left = looking from the rear to the nose) |
| MPU6050 SDA / SCL | 8 / 9 (sensor on 3V3 and GND) |
| CAN TX / RX (MCP2551 TXD / RXD) | 21 / 20, the pins marked TX / RX (`PIN_CAN_TX`, `PIN_CAN_RX` in Config.hpp) |
| Arming LED | 10 (solid = armed, slow blink = disarmed, fast = failsafe) |

The C3 has a single 160 MHz RISC-V core, shared by the control loop, WiFi and the web page. On this chip the
loop runs in its own task, woken by a timer every 2 ms, and sleeps in between, so a web page request never delays
a tick (`startControlLoop` in the sketch). The C3 has no MCPWM, so its outputs use LEDC, as the S3 did. Its
console and uploads go through the chip's own USB port, so GPIO20/21 (UART0) are free for CAN. GPIO21 carries the
boot ROM's messages for a few ms after every reset: the other nodes count some bus errors then and carry on. Keep
servos and ESCs off GPIO2, 8 and 9 (boot strapping pins; 9 is the BOOT button).

**Unit 2: ESP32 DevKit (flight controller)**

| Signal | GPIO |
|---|---|
| ESC left / right | 19 / 18 |
| Servo left / right | 16 / 17 |
| MPU6050 SDA / SCL | 21 / 22 (sensor on 3V3 and GND) |
| CAN TX / RX (MCP2551 TXD / RXD) | 25 / 26 |
| Status LED | 2, on-board blue LED (slow blink = disarmed, solid = armed, fast = failsafe) |

GPIO6-11 of the DevKit are its flash, which is why its pins differ from the SuperMini's. Avoid GPIO0, 2, 5, 12
and 15 for anything that is driven at power-on (boot strapping pins). Both units have the IMU turned 90 degrees
(X arrow to the right motor), measured with the tilt test (unit 1 on its earlier S3 board):
`IMU_AXIS_MAP = {{1, 0, 2}, {+1, -1, +1}}`. With the link on CAN, unit 2's USB console takes typed commands and
uploads work with the bus connected.

Unit 2's servo/ESC outputs use the ESP32's MCPWM peripheral instead of LEDC: on the classic ESP32 an LEDC
write blocked for up to 20 ms and the 500 Hz loop dropped to 50-340 Hz (see lib/PwmOutput).

**ESP32-S3 SuperMini (receiver bridge and chain master, in use since Dec 2026)**

| Signal | GPIO |
|---|---|
| Receiver CH1 (roll), CH2 (pitch), CH3 (throttle), CH4 (yaw) | 8, 9, 10, 11 |
| Receiver CH5 / CH6 | 12 / 13: drive the joint servos (below) |
| CAN TX / RX (MCP2551 TXD / RXD) | 43 / 44, the pins marked TX / RX |
| Joint servos 1-6 | 2, 3, 4, 5, 6, 7. RC source (default): servos 1-3 (GPIO 2-4) follow CH5, servos 4-6 (GPIO 5-7) follow CH6, pulse for pulse; a channel that stops leaves its servos where they are. `joint rc off`: each holds the pulse set with `joint <n> <us>`. `joint save` keeps the pulses and the source |
| Status LED | 48, the on-board RGB LED (green blink = receiver ok, blue fast = receiver lost, red = chain armed) |

Build `pio run -e s3_supermini` in bridge_s3/. The console is the S3's own USB port. The servos move to
their pulses as soon as the bridge boots and they have power. The older bridge firmware on this board (6 channels,
joint servos from CH5/CH6) is backed up in [firmware_backups/](firmware_backups/).

**Bit rate:** every node runs CAN at **250 kbit/s** (`rclink::CAN_KBPS`). On this wiring 500 kbit/s gave about one
bus error per ten frames, 250 kbit/s none. A node on another rate (for example the [can_test/](can_test/) sketch,
500 kbit/s by default) floods the bus with errors: flash all nodes with the same rate.

**ESP32-WROOM-32U (the first receiver bridge, env esp32_wroom)**

| Signal | GPIO |
|---|---|
| Receiver CH1 (roll), CH2 (pitch), CH3 (throttle), CH4 (yaw) | 33, 32, 35, 34 |
| CAN TX / RX (MCP2551 TXD / RXD) | 25 / 26 |
| Status LED | 2, the blue on-board LED on most dev boards |

The pins are set at the top of [bridge_s3/src/main.cpp](bridge_s3/src/main.cpp). Any
other free I/O pins work for the channels, but avoid GPIO0, 2, 5, 12 and 15 (boot strapping pins: a receiver
driving them can stop the board from booting) and GPIO6-11 (flash). GPIO34 and 35 are
input only with no internal pull-down: with the receiver unplugged they float, which only shows as `LOST`; a 10k
resistor to GND on each gives a clean idle level. The WROOM-32U has a u.FL connector instead of a PCB antenna; the bridge
does not use WiFi, so it runs without an antenna.

Connect the grounds of all boards, the transceivers, the receiver, the ESCs and the servo supply. Neither chip has
5 V tolerant inputs; the FS-iA6B outputs 3.3 V signals even when powered from 5 V. The receiver can be powered from
the WROOM board's 5V (VIN) pin while it is on USB, or from the UBEC in flight. Do not power the servos from either
board; use the UBEC as before.

## RC frame on the bus

One CAN frame every 10 ms (100 Hz), 250 kbit/s, standard ID **0x080**, 8 data bytes
([common/RcLink/RcLink.hpp](common/RcLink/RcLink.hpp)):

```
seq | flags | CH1..CH4 packed as four 12-bit values, little endian (pulse width in µs)
```

- `flags` bit 0 is set when the bridge lost the receiver (no pulses for 100 ms).
- `seq` counts frames, so the flight controller can count lost frames.
- The CAN controller adds its own CRC, acknowledge and retransmission, so the frame carries no checksum of its own.
- 0x080 is below every other ID planned for the chain, so the sticks win arbitration when the bus gets busy.

Each flight controller goes to failsafe (motors off) when no valid frame arrives for 100 ms, or when a frame carries the
"receiver lost" flag. The receiver failsafe on the FS-i6 must still be set, as in
[../docs/SETUP_AND_TUNING.md](../docs/SETUP_AND_TUNING.md), because the FS-iA6B keeps pulsing after the radio
link drops.

## Chain mode: joined modules

When modules are joined into one body, their own pitch and yaw loops would fight: each one acts on the same body,
neither can use the strongest lever (moving thrust from one module to the other), and their I terms wind up against
each other. In chain mode the bridge runs those loops once, for the whole body, and each module keeps only what is
really its own: the roll on its free swivel around the link tube.

First version: **two modules on a straight line**, joint locked straight, modules on free swivels.

| Axis | Who | How |
|---|---|---|
| roll (module on its swivel) | each module | its own roll loop, motors left/right; the master sends the angle (roll stick: both lean, the body slides sideways) |
| pitch of the line | master | pitch angle P → rate PID → thrust moved between the modules: nose down = front pushes less, rear more |
| yaw of the line | master | yaw rate PID → both modules tilt their rotors opposite ways (servo yaw) |
| throttle | master | collective from the stick, capped at `thr` |
| roll of the tube about the line | nobody | free swivels cannot pass a moment about the tube; it hangs (keep mass below the tube) |

**Frames** ([common/ChainLink/ChainLink.hpp](common/ChainLink/ChainLink.hpp)):

| ID | Direction | Rate | Content |
|---|---|---|---|
| 0x090 + unit | master → module | 200 Hz | ARM flag, throttle, tilt, yaw (servo command units), roll target |
| 0x0A0 + unit | module → master | 250 Hz | ARMED/READY/FAILSAFE/FAULT, pitch, pitch rate, yaw rate, roll | (both modes)
| 0x0B0 + unit | bridge → module | on request | settings: get / set one value, save, level cal, gyro cal, defaults |
| 0x0C0 + unit | module → bridge | on request | the reply: status and the value now in use |
| 0x0D0 + unit | module → bridge | 5 Hz | mode, state, why it would not arm, loop rate, gyro calibrated |
| 0x0E0 + unit | module → bridge | 50 Hz | ESC and servo pulses it writes (4 × 12 bit), roll at 0.01° (for the flight recorder and the Modules table) |

**Modes are automatic on the modules.** A module switches to actuator mode when setpoints for its unit number
arrive and back to standalone when RC frames arrive, but never while armed. The status line shows `[ACT ...]` and
`master ok thr .. tilt .. yaw .. roll ..` in actuator mode.

**Safety rules built in:**

- A module cuts its motors (FAILSAFE) when its setpoints stop for 100 ms, and arms only on a fresh off → on change
  of the master's ARM flag while it is disarmed and ready (gyro calibrated, level, master throttle low). A module
  that disarmed itself never re-arms on its own.
- The master arms only when both modules report READY (throttle low + yaw right 1 s, as before) and disarms
  everything when the radio is lost, when a module's telemetry stops, when a module stops reporting ARMED, on
  throttle low + yaw left 1 s, after 15 s at low throttle, or when `k` is typed on the bridge console.
- No thrust shift and no I terms below `ion` collective (0.20): nothing reacts on the ground at idle.

**Bridge console (USB, 115200):**

| Command | Effect |
|---|---|
| `mode chain` / `mode single` | switch (disarmed, throttle low); saved |
| `k` | kill: disarm at once |
| `g` | show the settings |
| `set <key> <value>` | e.g. `set pp 0.002`; `set pitch 0` / `set yaw 0` switch a loop off |
| `units 1 2`, `swap`, `rev <unit>` | which unit is the front, swap front/rear, mark a module mounted nose to the back |
| `save`, `defaults` | store in flash / back to the defaults (`save` is refused while armed: a flash write freezes the loops) |
| `trim p <±deg>`, `trim r <±deg>`, `trim 0` | pitch / roll trim, relative, also while flying; `set pt` / `set rt` absolute |
| `rec`, `rec clear` | flight recorder: the saved flights and their download links / delete them |

Keys: `thr` collective cap (0.60), `diff` largest thrust shift (0.15), `ion` (0.20), `mp`/`mr` full-stick pitch /
roll angle (15°), `my` full-stick yaw rate (60°/s), `pa` pitch angle P (3.0), `pr` max pitch rate (60°/s),
`pp pi pd pil pout` pitch rate PID, `yp yi yd yil yout` yaw rate PID, `pt` / `rt` pitch / roll trim (°, see
below). The gains are starting points; tune them on the stand.

**Drift and trims.** Nothing measures position yet, so the bridge holds the body level, not in place: any error in
"level" tilts the thrust and the robot keeps accelerating that way, about 0.17 m/s² per degree. In this order:

1. Level calibration of each module (panel, Module settings: level cal), tube horizontal, module upright on its
   swivel. A new module board starts without one.
2. Servo trims (`tl`, `tr`) so both rotors of each module stand vertical at zero command (the Modules table shows
   the servo pulses live).
3. Fly, and trim what is left with the panel's Trims card, also while flying, 0.25° per press: drifts forward →
   pitch −, back → pitch +, left → roll +, right → roll −. Land, then save.

The flight recorder's summary gives the same answer from a flight: the average pitch and roll targets held (stick +
trim) are the trims it needs, if the pilot was holding it in place ("use as trims" on the panel).

In chain mode the bridge prints, four times a second:

```
CHAIN DISARMED thr 0.00 | pitch  +5.1 (set  +0.0) q   +0.2 r   -0.1 | shift -0.031 yaw +0.00 | U1 front RDY p+5.2 r+0.4 250/s | U2 rear RDY p+5.0 r-1.0 250/s | at half throttle: U1 0.53 U2 0.47
```

### Two-link stand test

Setup as flashed on 4 Dec 2026: bridge = S3 SuperMini (chain mode, saved), unit 1 = front C3, unit 2 = rear C3,
all at 250 kbit/s. Bridge console: `pio device monitor -p COMx` in bridge_s3/ (115200); each module's
console on its own USB port, `s` switches its status line on. The propellers stay on: every powered step is
clamped or held on a stand, nobody stands in the plane of the props, and the flight battery is connected only for
the step itself (never while flashing). Ways to stop: `k` on the bridge console, throttle low + yaw left 1 s,
unplug the battery.

**0. Before:** the FS-i6 failsafe must drive the throttle channel below 975 us (switch the transmitter off: the
bridge LED blinks blue fast and arming is refused). On the bridge, `g` must show `mode CHAIN`, front unit 1,
rear unit 2.

**1. Battery off, USB only (sensors and bus only):**
   - Lower the front end (unit 1's end) 10-20 deg: the bridge's `pitch` goes positive, `U1 p` and `U2 p` both
     positive; `at half throttle` U1 rises above 0.50, U2 drops below. One unit negative: it is mounted nose to the
     back, `rev <unit>`. The other end counts as the front: `swap`. Then `save`.
   - Tilt each module on its swivel, right side down (looking from the rear to the front): its `r` on the bridge
     line goes positive. Negative: that module's IMU_AXIS_MAP is wrong (unit 2's is assumed equal to unit 1's).
   - Turn the line nose left (counter-clockwise seen from above): the bridge's `r` goes positive, `yaw` negative.
   - Roll stick right: the module consoles show `roll +15.0` as the master's target; pitch stick forward: the
     bridge shows `set +15`.

**2. Battery on, disarmed (servos powered, motors off):**
   - The joint servos go to their pulses (1500 us at first): `joint <n> <us>` until the joint is straight, then
     `joint save` (n = 1..6 = GPIO 2..7).
   - Turn the line nose left by hand: on both modules the rotors tilt against the turn (left rotor forward, right
     rotor back, looking from the rear).

**3. Clamped tube (swivel roll hold):** clamp both tubes firmly next to the joint, joint straight. On the bridge
`set pitch 0` and `set yaw 0`. Arm (throttle low + yaw right 1 s): `ARMED - both modules armed`, motors idle. Raise
the throttle slowly past a third of the stick: above `LIFTOFF_THROTTLE` (0.20 collective) each module holds itself
level on its swivel. Push one gently with a stick: it comes back. Roll stick: both lean, then come back. Throttle
low, disarm.

**4. Pitch see-saw:** pivot the pair at its centre of gravity, roll and yaw blocked. `set pitch 1`, `set yaw 0`,
start soft: `set pp 0.001`, `set pi 0`, `set pd 0`. Arm, throttle up until it is nearly light on the pivot. It
must hold level and follow the pitch stick. Raise `pp` in small steps until it starts to wobble, then back off by
a third; add `pd` (0.00003-0.0001) to damp and `pi` (0.001-0.002) for a steady offset. `save`.

**5. Pitch and yaw stand:** free yaw too, `set yaw 1`, tune `yp` (start 0.002) and `yi`, `save`.

**6. Tethered hover in the net:** raise `LIFTOFF_THROTTLE` in the module Config.hpp from its 0.20 bench value
(reflash both modules), raise the bridge's cap `set thr` to cover hover, tether, then a free hover.

`mode single` (disarmed, throttle low) goes back to every module flying itself; the images in
[firmware_backups/](firmware_backups/) restore the firmware the boards had before.

## Control panel (on the S3 bridge)

The modules' own WiFi pages are off since 5 Dec 2026: their single core is left to the control loop, and everything
is set from one page on the bridge. Join WiFi **SAAR-Bridge** (password `saar12345`) with a phone or laptop and
open **http://192.168.4.1**.

| Part | What it shows / does |
|---|---|
| Header | mode (switch single / chain), arm state, radio and CAN health, a **KILL** button (same as `k`) |
| Arming checklist | what the arm gesture needs right now, each with a tick or a cross: chain mode, radio, throttle low, the gesture itself, each module on the bus and ready, with the module's own reason (gyro not calibrated, not level, no commands...) |
| Radio | the six receiver channels as bars, CH1-CH6 (CH5/CH6 on GPIO 12/13, shown only) |
| Body | pitch and its set point, pitch and yaw rate, heading (integrated, drifts, reset button), collective, thrust shift, yaw command |
| Shape | top and side view of the links around the centre of gravity, joint angles |
| Modules | each unit: state, pitch, roll (0.01°), rates, frames per second, the ESC and servo pulses it writes |
| Trims (drift) | pitch and roll trim, ± 0.25° buttons that work while flying, zero, save (disarmed) |
| Flight recorder | recording / saving state; the last two flights with their summary (held pitch / roll target = trims needed, average body pitch, yaw rate, thrust shift, yaw command, hover collective, each module's roll, servo pulses, left-right ESC difference), "use as trims", **download CSV** |
| Chain loops | every master setting with its value and a set field; pitch / yaw loop switches, swap, defaults, save |
| Joint servos | each pulse, set and save |
| Module settings | each module's roll / pitch / yaw rate P I D and angle P, servo trims, level; read all, level cal, gyro cal, defaults, save (over CAN, refused while armed) |
| Shape setup | link length; for each servo: which joint, yaw or pitch, the pulse that holds it straight, degrees per µs |
| Console | any console command, and the bridge's answers |

Every button sends the same line the USB console takes, so the console does everything too: `m <unit> refresh`,
`m <unit> set rp 0.001`, `m <unit> save`, `m <unit> level`, `m <unit> gyro`, `shape servo 1 1 y 1500 0.09`,
`shape len 0.3`, `shape save`, `heading 0`, `json` (the page's state). A module's own page comes back with a build
flag: `-DBICOPTER_WEB=1`.

**Flight recorder** ([lib/FlightRecorder](bridge_s3/lib/FlightRecorder/FlightRecorder.hpp)): no USB
cable can stay on in flight, so the bridge records every flight itself. From arming (the master in chain mode, any
module in single mode) to 2 s after the disarm, 50 samples a second go to a ring in the S3's PSRAM (~138 s; a longer
flight keeps its last 138 s). After landing, while nothing is armed, the flight is written to the bridge's flash
(LittleFS) in 2 KB pieces; arming is refused for those few seconds ("saving the flight log"). The newest two flights
stay, also after power off. Download: the panel's button, or `http://192.168.4.1/api/rec?f=0` (newest) / `f=1`.
The CSV starts with `#` lines (bridge settings, both modules' settings, why it ended, the summary), then one row per
sample: sticks, collective, pitch / roll targets and trims, body pitch / rates / heading, thrust shift, yaw command,
and per module: flags, pitch, roll, rates, throttle setpoint, ESC and servo pulses. Python: `pandas.read_csv(f,
comment='#')`. The modules need the firmware from 5 Dec 2026 or later for the pulses (otherwise those columns are 0).

**What the bridge estimates:** the body's pitch and rates (the modules' IMUs), a heading from the integrated yaw rate
(drifts by degrees per minute), the joint angles from the pulses it sends the joint servos (no feedback: set the
straight pulse and degrees per µs of each servo first), the link positions by forward kinematics (same convention as
the team's simulation) and the centre of gravity (equal link masses assumed).

## Later, with more sensors

Not possible with today's sensors, kept for when they are added:

| Estimate | Needs | Then |
|---|---|---|
| Position and velocity (hold a point, fly a path) | a downward optical-flow + distance sensor (e.g. PMW3901 + VL53L1X) on the bridge, or motion capture / camera tracking in the net, or GPS outdoors (metres) | a position loop on the bridge, waypoints from the planner |
| Absolute heading | a magnetometer (away from motors and battery cables) or camera tracking | heading hold without drift |
| Roll of the tube about a straight line | an IMU fixed to a link (e.g. on the bridge board), free swivels pass no information about it | the line's own roll, the joint axes' real directions |
| Real joint angles | encoders / potentiometers on the joints (hobby servos report nothing) | the shape from measurement, not from commands |
| Altitude | the distance sensor above, or a barometer | altitude hold |
| Better body attitude | the modules' accelerometers in the telemetry (more bus load: go back to 500 kbit/s once the wiring margin is fixed) | a fused attitude of the whole body |

## Build and flash

ESP32-WROOM-32U (receiver bridge; if the upload stops at `Connecting...`, hold BOOT until it starts):

```bash
cd bridge_s3
pio run -e s3_supermini -t upload --upload-port COMx   # the S3 SuperMini bridge (esp32_wroom for the WROOM-32U)
pio device monitor -p COMx                            # status line; h = help, mode chain / mode single, k = kill
```

Flight controllers (if the upload does not start, hold BOOT, press RST, release BOOT). With more than one board
on USB, name the port:

```bash
cd module_c3
pio run -e supermini -t upload --upload-port COMx   # unit 1
pio run -e devkit2 -t upload --upload-port COMy     # unit 2
pio device monitor -p COMx        # 'h' for help, 's' status, 'r' sticks
```

## Live IMU viewer

[tools/imu_viewer/](tools/imu_viewer/) shows the flight controller's attitude live as a 3D bicopter in the
browser, with roll/pitch and gyro strip charts. It needs only Python 3 and pyserial and works offline:

```bash
python tools/imu_viewer/imu_viewer.py COM13    # opens http://127.0.0.1:8765
```

It opens the port without resetting the board and turns on the console's `v` stream (50 Hz, integers). It works
with any unit whose console takes typed commands, and reconnects by itself when the board is replugged or
reset. Use it for the tilt test: right side down must show +roll, nose down +pitch.

## First checks, propellers off

1. **Receiver.** On the WROOM-32U's console each stick moves only its own channel, about 1000-2000 µs, and the
   line shows `rx ok`. `RX LOST` means no pulses: check the signal wires on GPIO33, 32, 35, 34 and the receiver GND.
2. **Bus.** The bridge's line shows `CAN RUNNING` with `tec 0`. `no module acknowledging` (tec 128 or more) means
   no flight controller answers: none is powered, or a transceiver, termination or GND is missing. On a flight
   controller's console, `s` switches the status line on: `rx ok (N frames, 0 missed, CAN RUNNING, 0 bus err)`,
   with the frame count rising by about 100 per second. A rising `bus err` count points to wiring, a missing
   120 Ω terminator or a node on another bit rate; a few after a board resets are normal.
3. **Sticks.** `r` on the console prints the four channels. Each stick must move only its own channel, in the
   directions given in [../docs/SETUP_AND_TUNING.md](../docs/SETUP_AND_TUNING.md).
4. **Failsafe.** Disarmed, unplugging the bridge's CAN wires (or powering the bridge off) shows `rx LOST` and
   arming is refused. Armed (propellers off), the same or switching off the transmitter with its failsafe set stops
   the motors within 0.1 s: the status shows `FAILSAFE` and the LED blinks blue. Throttle low with the link back
   returns to disarmed.
5. **Sensor, servos and motors:** the same bench checks as for the original model (Appendix B of the report).

**Status LED (unit 2, GPIO2):** slow blink = disarmed; solid = armed; fast blink = failsafe (no link or receiver
lost); very fast = fault or gyro calibration. Unit 1 has no status LED; its web page and console show the state.
**WROOM-32U (GPIO2):** slow blink = receiver ok, fast blink = receiver lost.

## Notes

- The C3 SuperMini has 4 MB flash; the firmware uses about 84 % of its 1.25 MB application partition (unit 2: 79 %).
- The MPU6050 module on this build answers with `WHO_AM_I 0x70` (an MPU6500-type chip); the firmware accepts it.
- The flight controllers acknowledge every frame on the bus but send nothing themselves yet; telemetry and
  setpoints come with the chain's actuator mode.
- Gains, level calibration and servo trims saved from the web page live in each board's own flash. A new or
  replaced flight controller starts with the gains in Config.hpp (the tuned values of units 1 and 2), level 0
  and no servo trim: do the level calibration and set the trims again on its web page.
