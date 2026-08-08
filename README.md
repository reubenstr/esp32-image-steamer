# esp32-image-steamer

![demo](images/demo.jpg)

Streams JPEG images using Python over a serial connection.

Shows a giant blinking eye as part of the demo.

The code was originaly developed for a Raspberry Pi Zero 2 to stream images over UART since the DSI port was being used by a camera. (tested and worked)

Sending scaled down images, 240x240 at quality=80, yields about 20FPS, while 320x320 at quality=95 yeilds about 10FPS.

## Hardware

The target LCD is a Waveshare ESP32-S3-LCD-2.8C that uses a ST7701 LCD driver. No other LCDs or MCUs were tested.

## Install Firmware

Requirements:
- VSCode
- PlatformIO extension

Open the firmware directory in VSCode.

Upload the firmware to the display using PlatformIO.

## Run the Streamer

Tested on Ubuntu 22.04.

Install the requirements (using venv is recommended):
```bash
pip install -r ./src/requirements.txt
```

Edit the serial port in the stream_forwarder.py.

```bash
python3 ./src/streamer.py
```

# AI Disclosure

Portions of the code was produced by Claude Code (Opus 4.8/5).