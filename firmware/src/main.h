#pragma once

#include <cstddef>
#include <cstdint>

//-----------------------------------------------------------------------------
// UART link to the host
//-----------------------------------------------------------------------------
//
// Serial  = USB CDC (ARDUINO_USB_CDC_ON_BOOT=1), used for human-readable logs.
// Serial0 = hardware UART0 on GPIO43/44, used for the frame stream. Those two
//           pins are the only ones this board leaves free: everything from
//           GPIO1..GPIO48 that is not listed here is taken by the RGB panel,
//           the I2C expander or the backlight (see ST7701_ESP32S3.hpp).
//
// 2 Mbaud 8N1 = 200 kB/s of payload. This is FIXED -- the host is a Raspberry
// Pi driving these pins directly, with no USB path available -- so it is a hard
// ceiling the frame size has to fit inside, not a knob:
//
//     fps = 200000 / bytes_per_frame
//
// At 20 fps that is a 10 kB budget per frame, i.e. 46:1 against the 460800-byte
// raw RGB565 screen.

inline constexpr uint32_t kLinkBaud = 2000000;
inline constexpr int kLinkRxPin = 44; // ESP RX  <- host TX
inline constexpr int kLinkTxPin = 43; // ESP TX  -> host RX

// The reader task drains this continuously, so it only has to cover the times
// the task is briefly busy elsewhere -- the once-a-second STAT line, which can
// block for ~100 ms if the USB CDC log is connected but not being read. At
// 200 kB/s that is 20 kB, so 64 kB is three times the worst case.
inline constexpr size_t kUartRxBufferBytes = 65536;

// Bytes in the 128-byte hardware RX FIFO that trigger the interrupt. The
// default is 120, leaving 8 bytes of headroom -- 40 us at 2 Mbaud -- before
// the FIFO overflows and data is simply gone. The panel's refill ISR holds a
// core for far longer than that, so this drops the threshold to leave ~480 us
// of slack instead.
inline constexpr uint8_t kRxFifoFullThreshold = 32;

//-----------------------------------------------------------------------------
// Wire protocol
//-----------------------------------------------------------------------------
//
//   'J' 'F' 'R' 'M'   magic, also the resync point after a corrupt frame
//   uint32  length    payload bytes, little endian
//   uint32  sequence  frame counter
//   uint16  checksum  additive sum of the payload bytes, mod 65536
//   uint8[] payload   one baseline JPEG, any subsampling
//
// There is deliberately no per-frame acknowledgement and no flow control. With
// the host waiting for an ACK before sending the next frame, throughput becomes
// 1/(write + decode + round-trip) instead of 1/max(wire, decode) and a single
// lost reply costs a full timeout, so the host streams continuously and the
// device keeps up or drops.
//
// Every frame is whole and self-contained, which is what lets the device throw
// away a stale frame the instant a newer one lands.
//
// The return path is telemetry only, line-based ASCII:
//
//   STAT rx=.. dec=.. kbps=.. drop=.. bad=.. decode_us=..
//
//   rx        frames per second arriving intact -- the link's real capability
//   dec       frames per second actually decoded and shown
//   drop      complete frames thrown away because the decoder was still busy
//   bad       frames that failed the checksum, i.e. bytes lost on the wire

inline constexpr uint8_t kFrameMagic[4] = {'J', 'F', 'R', 'M'};
inline constexpr size_t kFrameHeaderBytes = 14;

// Big enough for a 480x480 JPEG at any sane quality.
inline constexpr size_t kMaxPayloadBytes = 96 * 1024;

// Three, so the reader always has somewhere to write: at most one slot holds a
// frame waiting to be decoded and one is being decoded, which leaves a third
// free. With two the reader would have to stall or clobber a frame mid-decode.
inline constexpr int kFrameSlots = 3;

// Decoding out of PSRAM makes the decoder pay bus latency on every read of the
// compressed data. Frames smaller than this get copied into internal RAM first
// -- one sequential PSRAM read instead of thousands of scattered ones.
inline constexpr size_t kStagingBytes = 32 * 1024;

//-----------------------------------------------------------------------------
// Decode
//-----------------------------------------------------------------------------
//
// Two things shape the write path, and both are on unconditionally:
//
// MCU-row strip staging. A 480x480 4:2:0 frame arrives from JPEGDEC as 128x16
// blocks, 4 per MCU row. Writing those straight through means 64 memcpys of
// 256 bytes per MCU row, each landing at a different place in PSRAM -- 1920
// short, scattered transfers per frame. Each row is assembled in internal RAM
// instead and handed to PSRAM as one contiguous 15360-byte write: 30
// sequential, cache-line-aligned transfers per frame.
//
// Scale to fit. The host chooses the frame size and it is not always the
// panel's; whatever arrives is stretched to 480x480, nearest neighbour, rather
// than drawn 1:1 into the top-left corner with stale pixels around it. The
// mapping is the standard one -- destination pixel d takes source pixel
// floor(d * source / panel) -- so an exact 2x source expands into clean 2x2
// blocks and every destination pixel is written exactly once. The arithmetic
// lives in Scaler.hpp; the decision is made per frame from the size JPEGDEC
// reports, since that is a property of the frame and not of the firmware.

//-----------------------------------------------------------------------------
// Display
//-----------------------------------------------------------------------------

// The panel is round: the framebuffer is square but only the inscribed circle
// is visible. Nothing here has to know about the shape -- a full 480x480 frame
// arrives either way.
inline constexpr uint16_t kMessageColor = 0xFFFF;      // white
inline constexpr uint16_t kMessageBackground = 0x0000; // black
inline constexpr int kMessageLength = 96;

inline constexpr const char *kWaitingMessage = "waiting for frame stream on uart0";

// Draws the measured frame rate over the bottom of the image. Set to 0 to see
// the stream untouched.
#ifndef SHOW_FPS_OVERLAY
#define SHOW_FPS_OVERLAY 1
#endif
