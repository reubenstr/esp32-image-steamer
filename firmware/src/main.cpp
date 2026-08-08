/*
  Project: esp32-image-streamer

  Display: Waveshare ESP32-S3-LCD-2.8C
*/

#include <cstring>

#include <JPEGDEC.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "FrameParser.hpp"
#include "Scaler.hpp"
#include "ST7701_ESP32S3.hpp"
#include "TextRenderer.hpp"
#include "main.h"

//-----------------------------------------------------------------------------
// Build-time check: is JPEGDEC's ESP32-S3 SIMD actually compiled in?
//-----------------------------------------------------------------------------
//
// JPEGDEC ships hand-written S3 assembly for the YCbCr->RGB conversion and the
// dequantise step, but it enables it only if esp-dsp's headers are reachable.
// That is a silent dependency: nothing warns you, the decode is just quietly
// 2x slower. This mirrors the condition and says so at compile time.
//
// If it reports DISABLED, add `espressif/esp-dsp` to lib_deps.
#if defined(ARDUINO_ARCH_ESP32) && !defined(NO_SIMD)
#if __has_include("dsps_fft2r_platform.h")
#include "dsps_fft2r_platform.h"
#if (dsps_fft2r_sc16_aes3_enabled == 1)
#pragma message("JPEGDEC ESP32-S3 SIMD: ENABLED (ycbcr + dequant)")
#define JPEGDEC_SIMD_EXPECTED 1
#else
#pragma message("JPEGDEC ESP32-S3 SIMD: DISABLED (aes3 not enabled for target)")
#endif
#else
#pragma message("JPEGDEC ESP32-S3 SIMD: DISABLED (esp-dsp headers not on the include path; add espressif/esp-dsp to lib_deps)")
#endif
#endif

#ifndef JPEGDEC_SIMD_EXPECTED
#define JPEGDEC_SIMD_EXPECTED 0
#endif

namespace
{

  ST7701Panel panel;
  bool panelReady = false;

  JPEGDEC jpeg;

  char shownMessage[kMessageLength] = {0};

  //-----------------------------------------------------------------------------
  // Frame slots
  //-----------------------------------------------------------------------------
  //
  // The reader fills one slot while the decoder works on another. `ready` is the
  // handoff: the newest complete frame, or -1 when the decoder has taken it. The
  // spinlock only ever guards a few integer assignments, never a copy.

  uint8_t *slotData[kFrameSlots] = {nullptr};
  size_t slotLength[kFrameSlots] = {0};

  portMUX_TYPE slotLock = portMUX_INITIALIZER_UNLOCKED;
  volatile int readySlot = -1;
  volatile int decodingSlot = -1;

  // Telemetry. Written by whichever task owns the number, read by the reader for
  // the STAT line; a torn read costs one wrong statistic, never a wrong frame.
  volatile uint32_t framesReceived = 0;
  volatile uint32_t framesDecoded = 0;
  volatile uint32_t framesDropped = 0;
  volatile uint32_t framesBad = 0;
  // Deliberately separate from framesBad. framesBad means bytes were lost on the
  // wire and is owned by the reader on core 0; this means the bytes arrived
  // intact and the decoder refused them, and is owned by loop() on core 1.
  volatile uint32_t framesDecodeFailed = 0;
  volatile uint32_t bytesReceived = 0;
  volatile uint32_t lastDecodeUs = 0;
  // The size the last frame arrived at, which is what says whether the scaler is
  // doing anything. Separate from sourceWidth/sourceHeight below on purpose:
  // those sit in the innermost loop of the blit and must stay non-volatile so
  // the compiler can keep them in registers.
  volatile uint16_t lastSourceWidth = 0;
  volatile uint16_t lastSourceHeight = 0;
  volatile float lastDecodeFps = 0.0f;

  // Staged into internal RAM before decoding when it fits; see main.h.
  uint8_t *stagingBuffer = nullptr;

  void showMessage(const char *message)
  {
    if (strncmp(shownMessage, message, kMessageLength) == 0)
    {
      return;
    }

    strncpy(shownMessage, message, kMessageLength);
    shownMessage[kMessageLength - 1] = '\0';

    text::drawMessage(panel.frameBuffer(), ST7701Panel::width,
                      ST7701Panel::height, shownMessage, kMessageColor,
                      kMessageBackground);
    panel.swapBuffers();
  }

  //-----------------------------------------------------------------------------
  // MCU-row strip staging
  //-----------------------------------------------------------------------------
  //
  // Gathers a whole MCU ROW in internal RAM -- where scattered writes are cheap
  // -- and hands PSRAM a single contiguous 480*16*2 = 15360-byte memcpy, instead
  // of letting each callback write its 16 rows to 16 different places in PSRAM.
  // See main.h. drawBlock() falls back to writing straight through if the
  // allocation failed.

  // Sized for the largest MCU row this panel can produce: full width, 16-tall
  // MCUs, RGB565. A half-scale or smaller-than-panel image uses part of it.
  constexpr int kStripHeight = 16;
  constexpr size_t kStripPixels =
      static_cast<size_t>(ST7701Panel::width) * static_cast<size_t>(kStripHeight);

  // Rows are laid out at the panel's full width regardless of how wide the
  // image is, so a block can be memcpy'd to its own x offset without any
  // repacking. stripFilled is how much of that pitch the image actually reached.
  uint16_t *stripBuffer = nullptr;
  int stripY = -1;     // source row this strip starts at, -1 = empty
  int stripRows = 0;   // source rows currently held
  int stripFilled = 0; // rightmost source pixel written in this band

  //-----------------------------------------------------------------------------
  // Scale to fit
  //-----------------------------------------------------------------------------
  //
  // The host chooses the frame size and it is not always the panel's. The
  // arithmetic is in Scaler.hpp; what lives here is only the per-frame state:
  // how big the frame being decoded is, and the two internal-RAM buffers the
  // scaled blit needs.

  // The size of the image being decoded, in its own pixels. Owned by loop()'s
  // core; the reader never touches it.
  int sourceWidth = ST7701Panel::width;
  int sourceHeight = ST7701Panel::height;
  bool scalingActive = false;

  uint16_t *columnMap = nullptr; // destination x -> source x, for sourceWidth
  int columnMapFor = 0;          // the sourceWidth it was built for, 0 = none
  uint16_t *scaleLine = nullptr; // one resampled destination row

  /// Tells the blit what size the frame it is about to receive is, and rebuilds
  /// the column map if that has changed. Cheap enough to call per frame.
  void setSourceGeometry(int width, int height)
  {
    sourceWidth = (width > 0) ? width : ST7701Panel::width;
    sourceHeight = (height > 0) ? height : ST7701Panel::height;

    // No buffers means no scaling: falling back to the 1:1 top-left draw is
    // merely wrong-looking, where a half-built column map would run off the end
    // of a staging buffer.
    scalingActive = columnMap != nullptr && scaleLine != nullptr &&
                    (sourceWidth != ST7701Panel::width ||
                     sourceHeight != ST7701Panel::height);

    if (scalingActive && columnMapFor != sourceWidth)
    {
      scaler::buildColumnMap(columnMap, ST7701Panel::width, sourceWidth);
      columnMapFor = sourceWidth;
    }

    lastSourceWidth = static_cast<uint16_t>(sourceWidth);
    lastSourceHeight = static_cast<uint16_t>(sourceHeight);
  }

  /// Copies a `width` x `rows` block of source pixels to the framebuffer,
  /// placing it by SOURCE coordinates (`x`, `y`) and scaling to the panel.
  ///
  /// `sourceStride` is the pixels between source rows, which is not always
  /// `width`: the strip below hands over a sub-rectangle of a full-panel-width
  /// buffer.
  void blitRows(const uint16_t *source, size_t sourceStride, int x, int y,
                int width, int rows)
  {
    uint16_t *frameBuffer = panel.frameBuffer();
    if (frameBuffer == nullptr || width <= 0 || rows <= 0 || x < 0 || y < 0)
    {
      return;
    }

    if (!scalingActive)
    {
      // 1:1 at the top-left, clipped. The source is the panel's own size in the
      // ordinary case, so this is the path that runs.
      if (x >= ST7701Panel::width)
      {
        return;
      }
      int copyWidth = width;
      if (x + copyWidth > ST7701Panel::width)
      {
        copyWidth = ST7701Panel::width - x;
      }

      for (int row = 0; row < rows; ++row)
      {
        const int destinationY = y + row;
        if (destinationY >= ST7701Panel::height)
        {
          break;
        }
        memcpy(frameBuffer + static_cast<size_t>(destinationY) * ST7701Panel::width + x,
               source + static_cast<size_t>(row) * sourceStride,
               static_cast<size_t>(copyWidth) * sizeof(uint16_t));
      }
      return;
    }

    scaler::blit(frameBuffer, ST7701Panel::width, ST7701Panel::height, source,
                 sourceStride, sourceWidth, sourceHeight, x, y, width, rows,
                 columnMap, scaleLine);
  }

  void flushStrip()
  {
    if (stripY < 0 || stripRows <= 0 || stripFilled <= 0)
    {
      return;
    }

    blitRows(stripBuffer, ST7701Panel::width, 0, stripY, stripFilled, stripRows);

    stripY = -1;
    stripRows = 0;
    stripFilled = 0;
  }

  //-----------------------------------------------------------------------------
  // JPEG decode
  //-----------------------------------------------------------------------------

  // JPEGDEC hands us a block of MCUs at a time. setPixelType(RGB565_LITTLE_ENDIAN)
  // already matched the panel's byte order, so each row is a straight copy.
  int drawBlock(JPEGDRAW *draw)
  {
    if (stripBuffer != nullptr && draw->iHeight <= kStripHeight && draw->x >= 0 &&
        draw->iWidth > 0 && draw->x + draw->iWidth <= ST7701Panel::width)
    {
      // A new band means the previous one is complete: JPEGDEC walks MCU rows in
      // raster order and never returns to one it has left, so there is no case
      // where a flushed band gets more pixels later.
      if (stripY != draw->y || stripRows != draw->iHeight)
      {
        flushStrip();
        stripY = draw->y;
        stripRows = draw->iHeight;
      }

      for (int row = 0; row < draw->iHeight; ++row)
      {
        memcpy(stripBuffer +
                   static_cast<size_t>(row) * ST7701Panel::width + draw->x,
               draw->pPixels + row * draw->iWidth,
               static_cast<size_t>(draw->iWidth) * sizeof(uint16_t));
      }

      if (draw->x + draw->iWidth > stripFilled)
      {
        stripFilled = draw->x + draw->iWidth;
      }
      return 1;
    }

    // Unstaged path: straight into the framebuffer. Also the fallback for a
    // block that does not fit the strip's assumptions -- a source wider than the
    // panel, which the strip has no room for -- which is why it still does its
    // own clipping rather than trusting the caller.
    int x = draw->x;
    int copyWidth = draw->iWidth;
    const uint16_t *source = draw->pPixels;

    if (x < 0)
    {
      source -= x; // skip the clipped-off columns of row 0
      copyWidth += x;
      x = 0;
    }
    // Clipped in SOURCE space; blitRows clips the destination. The two are the
    // same thing only when the frame is already the panel's size.
    if (x + copyWidth > sourceWidth)
    {
      copyWidth = sourceWidth - x;
    }
    if (copyWidth > 0)
    {
      blitRows(source, static_cast<size_t>(draw->iWidth), x, draw->y, copyWidth,
               draw->iHeight);
    }

    return 1; // keep going
  }

  bool decodeToPanel(uint8_t *data, size_t length)
  {
    if (stagingBuffer != nullptr && length <= kStagingBytes)
    {
      memcpy(stagingBuffer, data, length);
      data = stagingBuffer;
    }

    if (!jpeg.openRAM(data, static_cast<int>(length), drawBlock))
    {
      return false;
    }

    setSourceGeometry(jpeg.getWidth(), jpeg.getHeight());

    jpeg.setPixelType(RGB565_LITTLE_ENDIAN);

    stripY = -1;
    stripRows = 0;
    stripFilled = 0;

    // No vsync wait here: we decode into the back buffer, which nothing is
    // scanning out. Waiting before the decode used to cost up to a full refresh
    // period per frame and bought nothing, because the decode spans several
    // refreshes. The wait that DOES matter is the one before the swap, in
    // presentAtVsync().
    const bool decoded = jpeg.decode(0, 0, 0) == 1;

    // A frame whose height is not a whole number of MCU rows leaves a partial
    // band behind.
    flushStrip();

    jpeg.close();
    return decoded;
  }

  //-----------------------------------------------------------------------------
  // FPS overlay
  //-----------------------------------------------------------------------------

#if SHOW_FPS_OVERLAY
  void drawOverlay(float fps)
  {
    char label[16];
    snprintf(label, sizeof(label), "%.1f FPS", fps);

    constexpr int scale = 3;
    const int textWidth = static_cast<int>(strlen(label)) * text::cellWidth * scale;
    int x = (ST7701Panel::width - textWidth) / 2;
    // Low enough to stay out of the way, high enough to stay inside the circle:
    // at y=410 the visible half-width is still ~150 px.
    const int y = 410;

    text::fillRect(panel.frameBuffer(), ST7701Panel::width, ST7701Panel::height,
                   x - 6, y - 4, textWidth + 12, text::cellHeight * scale + 8,
                   kMessageBackground);

    for (const char *character = label; *character != '\0'; ++character)
    {
      text::drawGlyph(panel.frameBuffer(), ST7701Panel::width,
                      ST7701Panel::height, *character, x, y, scale, kMessageColor);
      x += text::cellWidth * scale;
    }
  }
#endif

  //-----------------------------------------------------------------------------
  // Reader task
  //-----------------------------------------------------------------------------

  uint8_t scratch[2048];

  int claimWriteSlot()
  {
    portENTER_CRITICAL(&slotLock);
    const int ready = readySlot;
    const int decoding = decodingSlot;
    portEXIT_CRITICAL(&slotLock);

    for (int slot = 0; slot < kFrameSlots; ++slot)
    {
      if (slot != ready && slot != decoding)
      {
        return slot;
      }
    }
    return 0;
  }

  void publishFrame(int slot, size_t length)
  {
    portENTER_CRITICAL(&slotLock);
    if (readySlot >= 0)
    {
      ++framesDropped;
    }
    slotLength[slot] = length;
    readySlot = slot;
    portEXIT_CRITICAL(&slotLock);
  }

  void reportStatistics(uint32_t elapsedMs)
  {
    const float rxFps = (framesReceived * 1000.0f) / elapsedMs;
    const float decFps = (framesDecoded * 1000.0f) / elapsedMs;
    const float kbps = (bytesReceived * 8.0f) / elapsedMs;

    lastDecodeFps = decFps;

    Serial0.printf("STAT rx=%.2f dec=%.2f kbps=%.0f drop=%lu bad=%lu nodec=%lu "
                   "src=%ux%u decode_us=%lu boot=%lu\n",
                   rxFps, decFps, kbps, (unsigned long)framesDropped,
                   (unsigned long)framesBad, (unsigned long)framesDecodeFailed,
                   (unsigned)lastSourceWidth, (unsigned)lastSourceHeight,
                   (unsigned long)lastDecodeUs, (unsigned long)millis());

    framesReceived = 0;
    framesDecoded = 0;
    framesDropped = 0;
    framesBad = 0;
    bytesReceived = 0;
  }

  struct SlotHandler
  {
    int slot = 0;

    uint8_t *beginFrame(size_t)
    {
      slot = claimWriteSlot();
      return slotData[slot];
    }

    void endFrame(size_t length, bool checksumOk)
    {
      if (!checksumOk)
      {
        ++framesBad;
        return;
      }

      ++framesReceived;
      bytesReceived += length + kFrameHeaderBytes;
      publishFrame(slot, length);
    }

    void rejectFrame() { ++framesBad; }
  };

  void readerTask(void *)
  {
    // This task is pinned to core 0, so the UART interrupt lands there too.
    Serial0.setRxBufferSize(kUartRxBufferBytes);
    Serial0.begin(kLinkBaud, SERIAL_8N1, kLinkRxPin, kLinkTxPin);
    Serial0.setTimeout(50);
    Serial0.setRxFIFOFull(kRxFifoFullThreshold);

    SlotHandler handler;
    FrameParser<SlotHandler> parser(handler);

    uint32_t windowStartMs = millis();
    uint32_t lastBytesMs = millis();
    uint32_t sinceYield = 0;

    for (;;)
    {
      const uint32_t now = millis();
      if (now - windowStartMs >= 1000)
      {
        reportStatistics(now - windowStartMs);
        windowStartMs = now;
      }

      if (parser.frameInProgress() && now - lastBytesMs > 500)
      {
        ++framesBad;
        parser.reset();
      }

      size_t available = Serial0.available();
      if (available == 0)
      {
        vTaskDelay(1);
        sinceYield = 0;
        continue;
      }
      if (available > sizeof(scratch))
      {
        available = sizeof(scratch);
      }

      const size_t got = Serial0.readBytes(scratch, available);
      if (got > 0)
      {
        lastBytesMs = now;
        parser.feed(scratch, got);
      }

      // Prevent watchdog reset if the data is stalled.
      if (++sinceYield >= 32)
      {
        sinceYield = 0;
        vTaskDelay(1);
      }
    }
  }

} // namespace

//-----------------------------------------------------------------------------
// Setup
//-----------------------------------------------------------------------------

void setup()
{
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);

  for (int slot = 0; slot < kFrameSlots; ++slot)
  {
    slotData[slot] = static_cast<uint8_t *>(
        heap_caps_malloc(kMaxPayloadBytes, MALLOC_CAP_SPIRAM));
    if (slotData[slot] == nullptr)
    {
      Serial.println("frame slot alloc FAILED");
      return;
    }
  }

  stagingBuffer = static_cast<uint8_t *>(
      heap_caps_malloc(kStagingBytes, MALLOC_CAP_INTERNAL));
  if (stagingBuffer == nullptr)
  {
    Serial.println("staging buffer alloc failed, decoding from PSRAM");
  }

  // Under 2 kB of internal RAM between them. Both are on the per-pixel path of
  // the scaled blit, so PSRAM would defeat the point of it (see Scaler.hpp);
  // setSourceGeometry() leaves scaling off if either allocation fails.
  columnMap = static_cast<uint16_t *>(heap_caps_malloc(
      ST7701Panel::width * sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  scaleLine = static_cast<uint16_t *>(heap_caps_malloc(
      ST7701Panel::width * sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  if (columnMap == nullptr || scaleLine == nullptr)
  {
    Serial.println("scaler alloc failed, frames will draw 1:1 at the top-left");
  }

  // Internal RAM or nothing: a strip in PSRAM would reintroduce exactly the
  // scattered writes it exists to eliminate, so drawBlock() falls back to
  // writing straight through if this fails.
  stripBuffer = static_cast<uint16_t *>(heap_caps_malloc(
      kStripPixels * sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  if (stripBuffer == nullptr)
  {
    Serial.println("strip buffer alloc failed, blitting straight to PSRAM");
  }

  if (!panel.begin())
  {
    Serial.println("panel FAILED");
    return;
  }

  panelReady = true;

  showMessage(kWaitingMessage);
  Serial.printf("ready, baud:%lu rx:%d tx:%d refresh:%dHz simd:%d "
                "free_psram:%u\n",
                (unsigned long)kLinkBaud, kLinkRxPin, kLinkTxPin,
                ST7701Panel::refreshHz, JPEGDEC_SIMD_EXPECTED,
                (unsigned)ESP.getFreePsram());

  // Core 0: the Arduino loop runs on core 1, so the reader gets a core to
  // itself and is never descheduled by a decode. 8 kB of stack because the
  // STAT line formats floats, and vsnprintf is not frugal.
  xTaskCreatePinnedToCore(readerTask, "uartReader", 8192, nullptr, 2, nullptr, 0);
}

//-----------------------------------------------------------------------------
// Main Loop
//-----------------------------------------------------------------------------

void loop()
{
  if (!panelReady)
  {
    delay(100);
    return;
  }

  portENTER_CRITICAL(&slotLock);
  const int slot = readySlot;
  if (slot >= 0)
  {
    decodingSlot = slot;
    readySlot = -1;
  }
  portEXIT_CRITICAL(&slotLock);

  if (slot < 0)
  {
    delay(1);
    return;
  }

  const uint32_t decodeStartUs = micros();
  const bool decoded = decodeToPanel(slotData[slot], slotLength[slot]);
  lastDecodeUs = micros() - decodeStartUs;

  if (decoded)
  {
#if SHOW_FPS_OVERLAY
    drawOverlay(lastDecodeFps);
#endif

    panel.presentAtVsync();

    ++framesDecoded;
    shownMessage[0] = '\0';
  }
  else
  {
    ++framesDecodeFailed;
  }

  portENTER_CRITICAL(&slotLock);
  decodingSlot = -1;
  portEXIT_CRITICAL(&slotLock);
}
