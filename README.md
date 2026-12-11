This is a i2s to Bluetooth bridge for Martendo32 or other retro-go based devices.
This firmware is compatible with the Martendo32 Black Edition.
You can enjoy fine stereo sound with the Martendo32 Mp3 Player App ;)
Simply use an M5 Atom Echo and connect it to the Martendo32.
Just put the Bluetooth Speaker / Headphones in pairing mode, and press the pairing button on the M5.
Once paired, it will re-connect on boot to the last paired device.

<img width="796" height="284" alt="image" src="https://github.com/user-attachments/assets/905247ed-44c6-47ca-95da-ff6137382512" />



Pin-Mapping
-----------

ESP32 M5Atom <->      Martendo32
---------------------------------

VCC5         <->      VCC5

GND          <->      GND	

GPIO 19      <->      NS4168 PIN3 (I²S BCLK)

GPIO 33      <->      NS4168 PIN2 (I²S LRCK)

GPIO 22      <->      NS4168 PIN4 (I²S DATA)

GPIO 39      ->       Pairing Button (connect Button to GND and GPIO39)

GPIO 27      ->       RGB Status LED (SK6812, NEOPIXEL LED)

GPIO 12      ->       Status LED (plain LED, flash rate = BT state)


ESP32-WROOM-32 <->    Martendo32 Black Edition
----------------------------------------------

VCC5         <->      VCC5

GND          <->      GND

GPIO 19      <->      NS4168 PIN3 (I²S BCLK)

GPIO 33      <->      NS4168 PIN2 (I²S LRCK)

GPIO 22      <->      NS4168 PIN4 (I²S DATA)

GPIO 4       ->       Pairing Button (connect Button to GND and GPIO4)

GPIO 27      ->       RGB Status LED (SK6812, NEOPIXEL LED)

GPIO 12      ->       Status LED (plain LED, flash rate = BT state)

GPIO 23      ->       ESP32-P4 IO9  (UART2 TX, command link TX)

GPIO 18      <-       ESP32-P4 IO8  (UART2 RX, command link RX)


 RGB Status LED:
 ---------------
 - green — streaming
 - blue — connected, no audio
 - orange pulse — connecting
 - purple pulse — disconnecting
 - red pulse — searching


P4 UART command interface
-------------------------

The WROOM can be controlled by the Martendo32 main MCU (ESP32-P4, retro-go) over a
dedicated UART2 link, so scanned Bluetooth devices can be shown on the P4 display
and selected there. UART0 (GPIO1/GPIO3) stays free for programming and debug logs.
(The complete P4-side development file — protocol, drop-in ESP-IDF driver for
retro-go, integration and test checklist — is in [`DOCS/P4_SIDE.md`](DOCS/P4_SIDE.md).)

Wiring: WROOM GPIO23 (TX) -> P4 IO9 (RX), WROOM GPIO18 (RX) <- P4 IO8 (TX),
common GND, 3.3 V logic, 115200 8N1. On the P4 side these pins are free in retro-go
(all Martendo32 targets): the display uses SPI2 on IO17–IO23, the SD card uses
SDMMC on IO39–IO44, audio I2S is on IO47–IO50, and the console is UART0/USB-Serial-JTAG.
IO8/IO9 (and IO29/IO30) are unused there. The two spare board connections
(WROOM IO2/IO5 <-> P4 IO29/IO30) are not needed for this link; IO2/IO5 are WROOM
strapping pins, so they are best left unused or used as plain post-boot GPIOs.

Protocol: plain-text lines terminated by `\n` (a `\r` is tolerated), commands are
case-insensitive. Device names are free text and always come last on a line
(after `name=`), so parse `name=` as "rest of line".

Commands (P4 -> WROOM):

- `PING` -> `PONG` (handshake; also watch for the boot-time `EVT READY proto=1`)
- `VERSION` -> `OK VERSION proto=1 name=MARTENDO32-BLUE`
- `HELP` -> `OK HELP ...`
- `STATUS` -> `STATUS bt=CONNECTED|CONNECTING|DISCONNECTING|DISCONNECTED mac=AA:BB:... mode=AUTO|SCAN|TARGET|IDLE scanned=<n> name=<name>`
- `SCAN [secs]` — start a manual scan (default 30 s, clamped 5–120). Devices are
  streamed as they are found, and the list is kept until the next `SCAN`.
  Replies `OK SCANNING secs=<n>`, then zero or more `DEV ...` lines, finally
  `EVT SCAN_END n=<count>` (also on timeout or `STOP`).
- `LIST` — re-send the collected devices as `DEV ...` lines, then `OK ENDLIST n=<count>`.
- `CONNECT <mac|index>` — connect to a device by MAC (`AA:BB:CC:DD:EE:FF` or 12 hex
  digits) or by 0-based index into the scanned list. The device must be in pairing
  mode / discoverable; pairing itself is handled by the Bluetooth stack exactly as
  with the pairing button. Replies `OK CONNECTING mac=...`; the result arrives
  asynchronously as `EVT CONNECTED ...`, `EVT CONNECT_FAILED mac=...` or
  `EVT CONNECT_TIMEOUT mac=...` (after 30 s). A successful manual connection is
  persisted as the last device (auto-reconnect on next boot, like the button).
- `DISCONNECT` — disconnect and stay disconnected (no auto-reconnect) until
  `CONNECT`, `RECONNECT`, `SCAN` or the pairing button is used.
- `RECONNECT` — reconnect to the last device (`ERR no_last_device` if none known).
- `STOP` — stop an ongoing scan/target wait; replies `EVT SCAN_END ...` (if a scan
  was running) plus `OK STOPPED`. A current audio connection is not touched.

Unsolicited events (WROOM -> P4), sent whenever the Bluetooth state changes:

- `EVT READY proto=1`
- `DEV mac=AA:BB:... rssi=-55 name=<name>` (during scan, once per new device; max 16 kept)
- `EVT CONNECTING mac=...`, `EVT CONNECTED mac=... name=<name>`,
  `EVT DISCONNECTING`, `EVT DISCONNECTED`
- `EVT SCAN_END n=<count>`, `EVT CONNECT_FAILED mac=...`, `EVT CONNECT_TIMEOUT mac=...`

Behaviour notes:

- Autonomous operation is unchanged: on boot the WROOM reconnects to the last
  device or connects to the first sink found; the pairing button still starts a
  fresh autonomous discovery. `SCAN`/`CONNECT` only take over while the P4 drives them.
- Starting a scan or a connection to a different device while audio is playing
  restarts the A2DP source (brief audio interruption, same as pressing the pairing button).
- A fresh discovery started from `SCAN`/`CONNECT` can take ~10 s before the first
  `DEV` line (library stack-up delay) — the P4 UI should show "scanning…" meanwhile.

P4-side (Arduino-ESP32) minimal example:

```cpp
#include <HardwareSerial.h>
HardwareSerial BTLink(2);   // UART2, no fixed pins on ESP32-P4

void setup() {
  BTLink.begin(115200, SERIAL_8N1, /*RX=*/9, /*TX=*/8);
}

void loop() {
  // poll BTLink.readStringUntil('\n') and dispatch on the first token:
  //   "EVT" / "DEV" -> update UI list/state, "PONG" / "STATUS" / "OK ..." -> replies
  // ...
  BTLink.println("SCAN 30");                 // collect devices (DEV lines stream in)
  // ... user picks one:
  BTLink.println("CONNECT 0");               // or "CONNECT AA:BB:CC:DD:EE:FF"
  // ... wait for "EVT CONNECTED ..." 
}
```

In retro-go (ESP-IDF) the equivalent is `uart_set_pin(UART_NUM_2, 8, 9, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE)`
after `uart_driver_install(UART_NUM_2, ...)`. Flashing the WROOM over its UART0
programming interface (GPIO1/GPIO3) is unaffected by this link, which uses
separate pins (GPIO18/GPIO23 <-> P4 IO8/IO9).


Flashing the Wroom module
-------------------------

The ESP32-WROOM-32 can be flashed over a 3.3 V USB-UART adapter with the merged image from the `v1.1.0` release:
[firmware_merged.bin](https://github.com/hagbardZ/i2s_a2dp_bridge/releases/download/v1.1.0/firmware_merged.bin).
It contains the bootloader, partition table and application and must be written to flash offset `0x0`.

SHA-256: `b02607ce732adce2f1ca128c26d7c4540622ac655e6992bf231753a78770e86b`

UART wiring for the Martendo32 Black Edition:

![Martendo32 Black Edition ESP32-WROOM-32 UART wiring](DOCS/Martendo32Black_Wroom_UART.png)

On the Martendo32 Black Edition, `EN` is button `SW_RESET1` and `GPIO0` is button `SW_BOOT2`. Because the project uses `upload_resetmethod = no_reset`, enter download mode manually: hold `SW_BOOT2` (GPIO0) low, briefly press `SW_RESET1` (EN), and keep `SW_BOOT2` held until flashing starts. Use 3.3 V only - do not connect 5 V.

With esptool:

```bash
pip install esptool
esptool.py --chip esp32 --port /dev/ttyUSB0 --baud 115200 write_flash 0x0 firmware_merged.bin
```

To erase the flash first:

```bash
esptool.py --chip esp32 --port /dev/ttyUSB0 erase_flash
```

Alternatively, with PlatformIO:

```bash
pio run -e esp32wroom -t upload
```

After flashing, release `SW_BOOT2` and press `SW_RESET1`. The serial monitor uses 115200 baud.


<img width="1024" height="768" alt="image" src="https://github.com/user-attachments/assets/d76b0194-4e14-4205-93d6-8873f79e31a2" />


<img width="1024" height="768" alt="image" src="https://github.com/user-attachments/assets/e14df0d5-c57d-4b40-8a42-918e1a69a7f6" />

