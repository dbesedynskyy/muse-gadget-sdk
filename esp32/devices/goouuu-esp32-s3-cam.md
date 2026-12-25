# GOOUUU ESP32-S3-CAM wiring

This wiring assumes the GOOUUU ESP32-S3-CAM with an ESP32-S3-WROOM-1-N16R8
(16 MB flash, 8 MB octal PSRAM), an OV2640 camera and the common GPIO map
documented for board V1.5. Check the module marking and board revision before
building or connecting hardware; earlier revisions and seller variants may
differ.

The built-in camera uses GPIO 4–13 and 15–18. The microSD slot uses GPIO
38–40, GPIO48 drives the onboard RGB LED, GPIO0 is BOOT, and GPIO43/44 are the
USB-UART console. Keep those pins reserved for those functions.

## INMP441 microphone and NS4168 amplifier

The wiring below uses I2S clocks shared by the input and output modules. It
keeps away from the camera, SD card, LED, USB and boot pins. GPIO numbers are
ESP32-S3 GPIOs (the board silkscreen uses `IO` labels).

| GOOUUU board | INMP441 mic | NS4168 amp board | Notes |
|---|---|---|---|
| GPIO1 | SCK | BCLK | Shared I2S bit clock |
| GPIO2 | WS | LRCLK | Shared I2S word select |
| GND | L/R | — | Select the left microphone slot |
| GPIO21 | SD | — | Microphone serial data output to ESP32 input |
| GPIO47 | — | DIN/SDATA | ESP32 audio output to amplifier input |
| 3V3 | VDD | — | Mic supply; keep mic logic at 3.3 V |
| 5V | — | VIN/VDD | NS4168 supply (3.0–5.5 V) |
| GND | GND | GND | Common ground |

Connect the speaker only across the NS4168 board's `SPK+` and `SPK-` (or
`VoP`/`VoN`) terminals. Both outputs are driven; do not connect either one to
ground. If the amp board exposes `CTRL`, set it per that board's guide. Set
INMP441 `L/R` to GND. The driver reads the left channel.
Use a speaker impedance supported by the amp board. Do not feed 5 V signals
into ESP32 GPIO.

## Firmware status

The experimental profile selects the [I2S driver](../main/voice_board_goouuu.c)
and the [Hey Muse voice task](../main/voice.c). After pairing on Wi-Fi,
send `>wake.on` over the CH340 USB-UART console to opt in. Say **Hey Muse** once and
wait for the greeting before speaking. Continue the call across turns.
Tap BOOT to hang up and resume local detection. Use `>wake?` for status and
`>wake.off` to hang up and disable detection. The service must allow live
calls. The LCDWiki MSP3526 displays an animated robot face with idle,
listening, thinking, speaking, and error expressions. Touch input and camera
capture are not wired into the UI yet.

Per-user settings can go in the ignored file
`devices/sdkconfig.goouuu-esp32-s3-cam.local`. For example, add
`CONFIG_MUSE_VOICE_CALL_THREAD_ID="your-thread-id"` there to target a private
conversation. The board build helper loads this optional overlay after the
public board profile. Do not commit or push the local overlay.

## LCDWiki MSP3526 SPI display

The 3.5-inch panel is the LCDWiki MSP3526: ST7796U, 320x480 native glass used
in landscape as a 480x320 SPI display, with FT6336U capacitive touch over I2C.
Power it from the board's 5 V pin; its backlight
draws about 95 mA and turns on when `LED` is left open. Keep grounds common.
The face display backend uses these pins:

| MSP3526 signal | GOOUUU connection |
|---|---|
| VCC | 5V |
| GND | GND |
| LCD_CS | GND (only SPI device on this bus) |
| LCD_RST | GPIO19 (firmware pulses the active-low reset) |
| LCD_RS / D/C | GPIO14 |
| SDI / MOSI | GPIO42 |
| SCK | GPIO41 |
| LED | Leave open; the panel pulls it high for backlight on |
| SDO / MISO | Not connected |
| CTP_SCL / CTP_SDA | Not used by status display; touch driver is pending |
| CTP_RST / CTP_INT / SD_CS | Not connected |

This map avoids the camera (GPIO4-13, 15-18), audio (GPIO1, 2, 21, 47),
microSD (GPIO38-40), UART0 (GPIO43/44), and boot strapping pins. The current
profile uses the CH340 USB-UART on GPIO43/44. GPIO19 drives LCD reset; leave
GPIO20 and the touch pins disconnected. Use the CH340 UART for programming and
console output, not native USB on GPIO19/20 while the LCD reset wire is used.

Board details cross-checked against the [GOOUUU ESP32-S3-CAM V1.5 user guide](https://www.phippselectronics.com/support/esp32-s3-cam-ov2640-2mp-wifi-camera-development-board-users-guide/?seq_no=2)
and [GOOUUU board pinout reference](https://github.com/profharris/GOOUUU_ESP32-S3-CAM). NS4168 voltage and signal names follow the [manufacturer datasheet](https://www.chipsourcetek.com/Uploads/file/NS4168.pdf).
