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
- **No lost presses**: a controller keeps every press in a queue and resends it until the master acknowledges it. The master keeps it until the PC bridge acknowledges it, and by default only then acknowledges it to the controller. Lost beacons are tolerated. A press made with unreliable sync is flagged `stale` instead of being dropped.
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
| Orange | No or outdated synchronisation. Presses are still sent but flagged `stale` |
| Short blue flash | Press acknowledged by the master (it has arrived) |
| Short red flash | Press not acknowledged after 1 s (it is still being resent), or a press was lost because the controller's queue was full |
| Short red flash | Beacon received (only with `DEBUG_RX_LED`) |

| Master LED | Meaning |
| --- | --- |
| Green | Running |
| Short blue flash | Beacon sent (every second) |
| Short red flash | Press received (only with `DEBUG_RX_LED`) |

After a controller starts, or after the master restarts, the controller is orange for about 15 seconds until it has enough beacons for a good estimate.

## Serial interface (master)

115200 baud, one JSON object per line, `\n`-terminated. Every object has a `t` field with its type. Lines that are not valid JSON (for example a half line right after the bridge connects) should be ignored.

### Messages from the master

```
{"t":"ready","mboot":3721004811,"fw":2,"ack_after_bridge":1}
{"t":"time","mboot":3721004811,"ts":21000412}
{"t":"hello","mboot":3721004811,"id":1,"mac":"A0:F2:62:D9:BA:7C","boot":912345678,"fw":2}
{"t":"press","mboot":3721004811,"id":2,"mac":"A0:F2:62:D9:BA:7C","boot":912345678,"seq":0,"btn":6,"ts":21581288,"stale":0,"fw":2}
{"t":"warn","code":"clicker_table_full","max":256,"mac":"..","replaced":".."}
{"t":"ok"}
{"t":"err","msg":"bad mac"}
```

- `ready`: the master started. `mboot` is a random id that changes at every start. `ack_after_bridge` shows the `ACK_AFTER_BRIDGE` setting.
- `time`: the master clock (`ts`, µs since the master started), printed once per second at each beacon. A new `mboot` means the master restarted and its clock started again at 0.
- `hello`: a controller announced itself (after it booted, or after the master restarted). Use this to learn which controllers are present, and to (re)send their colour.
- `press`: a button press.
  - `id`: line id, unique per `mboot`. Acknowledge it with `{"t":"ack",...}`.
  - `mac`, `boot`, `seq`: the controller, its random boot id and the press number since that boot. Together they identify a press uniquely. Use them to drop duplicates.
  - `btn`: the button, 1 to 6 (GPIO 0, 1, 2, 4, 5, 6).
  - `ts`: the press time in µs on the master clock of this `mboot`. Compare these between controllers to find who was first. The order of the lines does not matter.
  - `stale`: 1 when the controller's clock sync was unsure at the moment of the press (or the press was made before the first beacon). Such a time can be off by more than the usual few µs.
  - `fw`: controller firmware version.
- `warn`: something the admin should know. `clicker_table_full`: more than 256 controllers were seen, the one seen longest ago was dropped from the master's duplicate filter. No press is lost, but duplicates of that controller can reach the bridge, which filters them on `mac` + `boot` + `seq`.
- `ok` / `err`: reply to a `led` command, or to a line the master did not understand.

`hello` and `press` lines stay in the master's queue (512 lines) and are printed again every second until the bridge acknowledges them. The same line can therefore arrive more than once. Other lines are printed once and are lost if nothing reads the port.

### Commands to the master

```
{"t":"ack","mboot":3721004811,"id":2}                     the bridge has stored line 2 (no reply)
{"t":"led","mac":"A0:F2:62:D9:BA:7C","r":60,"g":0,"b":0}  set the LED colour of one controller (0-255)
{"t":"led","mac":"ALL","r":40,"g":0,"b":40}               set the LED colour of all controllers
{"t":"time","q":17}                                       reply with the master time now, echoing q
```

- `ack` must carry the `mboot` of the line. An ack with another `mboot` (from before a restart) is ignored, so it cannot remove a new line with the same `id`.
- `time` replies with `{"t":"time","mboot":..,"ts":..,"q":17}`. With the send and receive times on the PC this gives a round-trip clock measurement (like NTP).

LED values above about 60 are very bright. The colour is kept in the controller's RAM only, so it is lost at power-off. The PC can resend it when the controller says `hello`. When a controller is not synchronised it shows orange regardless of the colour.

### When does the controller get its ACK?

Set at the top of `master.ino`:

- `ACK_AFTER_BRIDGE 1` (default): the master acknowledges a press to the controller only after the bridge acknowledged the line. Nothing is lost if the master restarts or the bridge is not running: the controller keeps the press and keeps resending it (up to once per second). The blue flash on the controller means the press reached the bridge.
- `ACK_AFTER_BRIDGE 0`: the master acknowledges as soon as the press is in its own queue. Faster feedback, but presses the bridge has not acknowledged yet are lost when the master restarts.

A controller sends one press at a time and keeps up to 64 more (plus 16 in its button buffer). With the bridge down for a long time, a busy controller can fill that up; further presses are then lost and the LED flashes red.

### Reading it from Python

```python
import json
import serial  # pip install pyserial

port = serial.Serial("/dev/ttyACM0", 115200, timeout=1)  # COM3 on Windows
port.write(b'{"t":"led","mac":"ALL","r":0,"g":40,"b":0}\n')

seen = set()
while True:
    try:
        msg = json.loads(port.readline())
    except ValueError:
        continue                                  # empty or partial line
    if msg["t"] == "press":
        key = (msg["mac"], msg["boot"], msg["seq"])
        if key not in seen:                       # the same press can arrive more than once
            seen.add(key)
            print("press from", msg["mac"], "button", msg["btn"], "at", msg["ts"], "us")
    if msg["t"] in ("press", "hello"):            # store it first, then acknowledge
        ack = {"t": "ack", "mboot": msg["mboot"], "id": msg["id"]}
        port.write((json.dumps(ack) + "\n").encode())
```

## How the timing works

Every second the master broadcasts a beacon containing its own microsecond timer. Each controller records when the beacon arrived on its own timer. The difference is the clock offset.

Two things make this harder than it looks:

1. **Jitter is one-sided.** A beacon can arrive late, but never early. Roughly a third to half of the beacons are late, by up to ~10 ms. So averaging does not work. The controller keeps the beacons of the last 60 seconds, selects the least late ones, and fits a **line** through them: the offset, and the **drift** of the two crystals (typically 1-12 µs per second between two boards).
2. **Clocks drift apart between beacons.** A press is converted to master time using the fitted offset and extrapolated with the drift to the exact moment of the press.

A press is timestamped inside the button interrupt, so the delay of the radio and the PC does not matter. Only the clock matters. The beacon also carries a random boot id so that controllers drop their old time base when the master restarts.

Measured with one physical button wired to two controllers: the reported time difference was within about ±10 µs once the window was filled, and up to ~50 µs during the first 45 seconds after a master restart.

## Radio protocol

All packets are ESP-NOW **broadcasts** to `FF:FF:FF:FF:FF:FF` (no pairing, works for any number of controllers). The sender is identified by the source MAC address of the packet. Packets for one controller carry its MAC inside the packet.

| Type | From | Purpose |
| --- | --- | --- |
| 1 `BEACON` | master | sequence number, master boot id, master time |
| 2 `PRESS` | controller | button, stale flag, firmware version, controller boot id, press number, master boot id, press time in master time |
| 3 `HELLO` | controller | firmware version, controller boot id (sent once after the first beacon of a master, after a random delay) |
| 4 `CMD` | master | target MAC (or broadcast), LED colour (sent 3x) |
| 5 `ACK` | master | target MAC, controller boot id, press number |

**Resending:** a controller sends its oldest unacknowledged press, and only moves on to the next one after the `ACK`. Without an `ACK` it resends after 30 ms plus a random 0-30 ms, then doubling up to 1 s. The press time is kept in the controller's own clock and converted to master time at every send. A press therefore gets a valid time even when it was made before the first beacon, or when the master restarted in between (the master ignores presses with a time from an older master boot; the controller resends them after the next beacon).

**Duplicates:** per controller boot the press numbers only go up, so the master ignores (but acknowledges again) any press at or below the last one it queued.

## Debug options

At the top of the sketches:

- `DEBUG_RX_LED` (both): red flash when a beacon (controller) or a press (master) is received.
- `DEBUG_SYNC` (controller): print the sync state for every beacon. Open the Serial Monitor of that controller to see it.

## Known limitations and ideas

- A `HELLO` is sent only once per master boot. If it is lost, the PC learns about the controller at its first press.
- LED commands have no acknowledgement. They are sent three times, which is enough in practice, but not guaranteed.
- Only the button *press* is reported, not the release.
- The master queue (512 lines) and the controller queues live in RAM. With `ACK_AFTER_BRIDGE 0` a master restart loses presses the bridge had not acknowledged yet.
- The master keeps track of up to 256 controllers for duplicate filtering (`MAXC`); more gives a `warn` line but loses no presses.
- Ideas: an identify/blink command, battery level reporting, round logic (start of round, early presses) on the PC or server, an Android phone as bridge instead of a PC.

## License

MIT
