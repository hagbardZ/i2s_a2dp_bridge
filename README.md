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


 RGB Status LED:
 ---------------
 - green — streaming
 - blue — connected, no audio
 - orange pulse — connecting
 - purple pulse — disconnecting
 - red pulse — searching


Flashing the Wroom module
-------------------------

The ESP32-WROOM-32 can be flashed over a 3.3 V USB-UART adapter with the merged image from the `v1.0.0` release:
[firmware_merged.bin](https://github.com/hagbardZ/i2s_a2dp_bridge/releases/download/v1.0.0/firmware_merged.bin).
It contains the bootloader, partition table and application and must be written to flash offset `0x0`.

SHA-256: `4c7523f56985c813f860901b4662eac44defff62ae802a503782fe7e05c4a428`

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

