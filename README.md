# ESP-NOW Wireless Buttons

Wireless game controllers built from cheap ESP32-C3 boards. Any number of **controllers** (boards with buttons) talk over ESP-NOW to one **master** (a board plugged into a PC). The master reports every button press with a **timestamp on a shared clock**, so you can tell who pressed first, even when the radio packets arrive out of order.

Made for quiz and party games where "who was first" matters. Designed for 30-50 controllers.

```
 controller ─┐
 controller ─┼── ESP-NOW broadcast ──► master ── USB serial ──► PC / server
 controller ─┘                           │
        ▲                                │
        └──────── time beacon, commands ─┘
```

## Features

- **Fair timing**: controllers synchronise their clocks to the master. Measured difference between two controllers pressing at the same moment is typically **under 10 µs**, and under 50 µs in the worst case (goal was 1 ms).
- **Unique ID without configuration**: each controller is identified by its MAC address. All controllers run identical firmware.
- **Robust**: every press is sent three times and de-duplicated by the master. Lost beacons are tolerated. A press that was made with unreliable sync is flagged `stale=1` instead of being dropped.
- **Remote LED colour**: the PC can set the LED colour of one or all controllers (e.g. team colours).
- **Simple PC interface**: line-based text over USB serial. Easy to read from Python or any other language.
- Controllers stay "dumb": names, teams and game logic live on the PC / server, not on the controller.

## Hardware

- 1 x master: ESP32-C3 board, connected to the PC by USB.
- N x controllers: ESP32-C3 board + up to 6 buttons, powered by USB or a LiPo battery.
- Developed on the **LOLIN C3 Pico**. Other ESP32-C3 boards should work. The onboard RGB LED (WS2812) is assumed to be on GPIO 7 and the buttons on GPIO 0, 1, 2, 4, 5 and 6. Change `LED_PIN` and `pins[]` in the sketches if your board differs.

### Wiring a button

Each button connects **one GPIO to GND**. The internal pull-up is used, so no resistor is needed. A press pulls the pin LOW.

- Use a 4-pin tactile switch across **diagonally opposite** pins. The two pins on the same side of such a switch are permanently connected to each other, so wiring GPIO and GND to the same side gives a button that is always pressed.
- The buttons can share one GND wire.
- Check with a multimeter in continuity mode: no beep when the button is released, beep when pressed.

If you use a battery, make sure the JST plug polarity matches the +/- marking on the board.

## Building and flashing

1. Install the Arduino IDE and add the **esp32 by Espressif Systems** board package (developed with version 3.3.x).
2. Select the board **LOLIN C3 Pico** (Tools > Board > esp32).
3. Set **Tools > USB CDC On Boot > Enabled**, otherwise `Serial` output does not show up.
4. Open `master/master.ino` and upload it to the master board.
5. Open `controller/controller.ino` and upload it to every controller. The same firmware goes on all of them.

If the upload does not start, hold the BOOT button, press RESET, then release BOOT.

> The master and the controllers share the packet formats. Always flash all boards from the same version of the code.

## LED meaning

| Controller LED | Meaning |
| --- | --- |
| Green (or the colour set by the PC) | Clock synchronised |
| Orange | No or outdated synchronisation. Presses are still sent but flagged `stale=1` |
| Short blue flash | Press sent |
| Short red flash | Beacon received (only with `DEBUG_RX_LED`) |

| Master LED | Meaning |
| --- | --- |
| Green | Running |
| Short blue flash | Beacon sent (every second) |
| Short red flash | Press received (only with `DEBUG_RX_LED`) |

After a controller starts, or after the master restarts, the controller is orange for about 15 seconds until it has enough beacons for a good estimate.

## Serial interface (master)

115200 baud, one message per line, `\n`-terminated.

### Messages from the master

```
Master ready.
HELLO A0:F2:62:D9:BA:7C
PRESS A0:F2:62:D9:BA:7C gpio=6 t=21581288 stale=0
PRESS A0:F2:62:DC:11:2C gpio=6 t=21581282 stale=0 dt_prev=-6
OK
ERR
```

- `HELLO <MAC>`: a controller announced itself (after it booted, or after the master restarted). Use this to learn which controllers are present, and to (re)send their colour.
- `PRESS <MAC> gpio=<n> t=<us> stale=<0|1>`:
  - `gpio` is the button that was pressed.
  - `t` is the press time in microseconds on the **master clock** (since the master booted). Compare these between controllers to find who was first. The order in which lines arrive is not important.
  - `stale=1` means the controller's clock sync was unsure at that moment.
  - `dt_prev` (debug aid) is `t` minus the previous press from a *different* controller.
- `OK` / `ERR`: reply to a command.

### Commands to the master

```
color A0:F2:62:D9:BA:7C 60 0 0     set the LED colour of one controller (r g b, 0-255)
color ALL 40 0 40                  set the LED colour of all controllers
```

Values above about 60 are very bright. The colour is kept in the controller's RAM only, so it is lost at power-off. The PC can resend it when the controller says `HELLO`. When a controller is not synchronised it shows orange regardless of the colour.

### Reading it from Python

```python
import serial  # pip install pyserial

port = serial.Serial("/dev/ttyACM0", 115200, timeout=1)  # COM3 on Windows
port.write(b"color ALL 0 40 0\n")

first = None
while True:
    line = port.readline().decode(errors="ignore").strip()
    if line.startswith("PRESS"):
        parts = line.split()
        mac, t = parts[1], int(parts[3][2:])
        if first is None or t < first[1]:
            first = (mac, t)
        print("press from", mac, "at", t, "us")
```

## How the timing works

Every second the master broadcasts a beacon containing its own microsecond timer. Each controller records when the beacon arrived on its own timer. The difference is the clock offset.

Two things make this harder than it looks:

1. **Jitter is one-sided.** A beacon can arrive late, but never early. Roughly a third to half of the beacons are late, by up to ~10 ms. So averaging does not work. The controller keeps the beacons of the last 60 seconds, selects the least late ones, and fits a **line** through them: the offset, and the **drift** of the two crystals (typically 1-12 µs per second between two boards).
2. **Clocks drift apart between beacons.** A press is converted to master time using the fitted offset and extrapolated with the drift to the exact moment of the press.

A press is timestamped inside the button interrupt, so the delay of the radio and the PC does not matter. Only the clock matters. The beacon also carries a random boot id so that controllers drop their old time base when the master restarts.

Measured with one physical button wired to two controllers: the reported time difference was within about ±10 µs once the window was filled, and up to ~50 µs during the first 45 seconds after a master restart.

## Radio protocol

All packets are ESP-NOW **broadcasts** to `FF:FF:FF:FF:FF:FF` (no pairing, no acknowledgements, works for any number of controllers). The sender is identified by the source MAC address of the packet.

| Type | From | Purpose |
| --- | --- | --- |
| 1 `BEACON` | master | sequence number, boot id, master time |
| 2 `PRESS` | controller | gpio, stale flag, press id, press time in master time (sent 3x) |
| 3 `HELLO` | controller | announces the controller (sent once after the first beacon, after a random delay) |
| 4 `CMD` | master | target MAC (or broadcast), LED colour (sent 3x) |

## Debug options

At the top of the sketches:

- `DEBUG_RX_LED` (both): red flash when a beacon (controller) or a press (master) is received.
- `DEBUG_SYNC` (controller): print the sync state for every beacon. Open the Serial Monitor of that controller to see it.

## Known limitations and ideas

- A `HELLO` is sent only once. If it is lost, the master does not learn about that controller until it restarts. A press from an unknown controller is still reported.
- Commands have no acknowledgement. They are sent three times, which is enough in practice, but not guaranteed.
- Only the button *press* is reported, not the release.
- The master keeps track of up to 64 different controllers for duplicate filtering (`MAXC`).
- Ideas: pairing a controller to a player name on the PC ("press your button"), an identify/blink command, battery level reporting, round logic (start of round, early presses) on the PC or server, an Android phone as bridge instead of a PC.

## License

Choose a license before publishing (for example MIT) and add it as `LICENSE`.
