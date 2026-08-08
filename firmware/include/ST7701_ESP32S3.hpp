#pragma once

/*
  Waveshare ESP32-S3-LCD-2.8C panel driver.
  2.8" round IPS, 480x480, ST7701S, 16-bit RGB565 parallel interface.

  Sources for every number in this file (nothing here is guessed):

    - Pins: Waveshare wiki, ESP32-S3-LCD-2.8C -> "Internal Hardware Connection"
      -> LCD table.
    - Register sequence, RGB timings and bounce buffer size: Waveshare's own
      demo for this exact board, Arduino/examples/LVGL_Arduino/
      Display_ST7701.{h,cpp} in files.waveshare.com/wiki/ESP32-S3-LCD-2.8C/
      ESP32-S3-LCD-2.8C-Demo.zip

  Three things have to happen, in this order, before a pixel appears:

    1. A TCA9554 I2C expander at 0x20 holds panel reset and the panel's SPI
       chip select -- neither is on an ESP32 GPIO.
    2. The ST7701S register sequence goes out over a bit-banged 9-bit SPI
       (1 D/C bit + 8 data bits) on GPIO2/GPIO1.
    3. esp_lcd builds the RGB panel: the 480 x 480 x 2 = 460 KB framebuffer in
       PSRAM, plus two DRAM bounce buffers that the driver refills as it scans.

  Why esp_lcd and not LovyanGFX's Bus_RGB? Because Bus_RGB does not work on
  this board: it streams the framebuffer straight out of PSRAM with no bounce
  buffer and re-arms its DMA from a VSYNC interrupt, and on this panel the
  result is one scan line repeated forever, completely unaffected by what the
  CPU writes into the framebuffer. esp_lcd's RGB driver is what Waveshare ships
  for this board.

  frameBuffer() hands you the panel's own buffer, so anything that can write
  RGB565 pixels -- Eye::render(), or an LGFX_Sprite pointed at it with
  setBuffer() if you want fonts and shapes -- lands directly in the scanned-out
  framebuffer with no copy and no push step.
*/

#include <Arduino.h>
#include <Wire.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_rgb.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// Set to 1 for a PWM-dimmable backlight, 0 to drive the pin permanently high.
// setBrightness() does nothing when this is 0.
#ifndef BACKLIGHT_PWM
#define BACKLIGHT_PWM 0
#endif

namespace st7701_2_8c
{

// Waveshare's ST7701S sequence for the 2.8" round panel, verbatim, packed as
// {command, argument count, arguments...}.
//
// 0xFF selects a command bank (BK0/BK1/BK3); the long 0xB0/0xB1 blocks are the
// positive/negative gamma curves, and the 0xE0..0xED blocks are the panel's
// source/gate timing. These values are panel-specific -- they are not
// interchangeable with any other ST7701 board.
//
// Split in two because sleep-out needs 120 ms to settle before anything else
// is sent.
static constexpr uint8_t kInitBeforeSleepOut[] = {
    0xFF, 5, 0x77, 0x01, 0x00, 0x00, 0x13,
    0xEF, 1, 0x08,

    // Command2 BK0
    0xFF, 5, 0x77, 0x01, 0x00, 0x00, 0x10,
    0xC0, 2, 0x3B, 0x00, // LNSET: 480 lines
    0xC1, 2, 0x10, 0x0C,
    0xC2, 2, 0x07, 0x0A,
    0xC7, 1, 0x00,
    0xCC, 1, 0x10,
    0xCD, 1, 0x08,
    0xB0, 16, 0x05, 0x12, 0x98, 0x0E, 0x0F, 0x07, 0x07, 0x09,
              0x09, 0x23, 0x05, 0x52, 0x0F, 0x67, 0x2C, 0x11,
    0xB1, 16, 0x0B, 0x11, 0x97, 0x0C, 0x12, 0x06, 0x06, 0x08,
              0x08, 0x22, 0x03, 0x51, 0x11, 0x66, 0x2B, 0x0F,

    // Command2 BK1: power rails and VCOM
    0xFF, 5, 0x77, 0x01, 0x00, 0x00, 0x11,
    0xB0, 1, 0x5D,
    0xB1, 1, 0x3E,
    0xB2, 1, 0x81,
    0xB3, 1, 0x80,
    0xB5, 1, 0x4E,
    0xB7, 1, 0x85,
    0xB8, 1, 0x20,
    0xC1, 1, 0x78,
    0xC2, 1, 0x78,
    0xD0, 1, 0x88,
    0xE0, 3, 0x00, 0x00, 0x02,
    0xE1, 11, 0x06, 0x30, 0x08, 0x30, 0x05, 0x30, 0x07, 0x30, 0x00, 0x33, 0x33,
    0xE2, 12, 0x11, 0x11, 0x33, 0x33, 0xF4, 0x00, 0x00, 0x00, 0xF4, 0x00, 0x00, 0x00,
    0xE3, 4, 0x00, 0x00, 0x11, 0x11,
    0xE4, 2, 0x44, 0x44,
    0xE5, 16, 0x0D, 0xF5, 0x30, 0xF0, 0x0F, 0xF7, 0x30, 0xF0,
              0x09, 0xF1, 0x30, 0xF0, 0x0B, 0xF3, 0x30, 0xF0,
    0xE6, 4, 0x00, 0x00, 0x11, 0x11,
    0xE7, 2, 0x44, 0x44,
    0xE8, 16, 0x0C, 0xF4, 0x30, 0xF0, 0x0E, 0xF6, 0x30, 0xF0,
              0x08, 0xF0, 0x30, 0xF0, 0x0A, 0xF2, 0x30, 0xF0,
    0xE9, 2, 0x36, 0x01,
    0xEB, 7, 0x00, 0x01, 0xE4, 0xE4, 0x44, 0x88, 0x40,
    0xED, 16, 0xFF, 0x10, 0xAF, 0x76, 0x54, 0x2B, 0xCF, 0xFF,
              0xFF, 0xFC, 0xB2, 0x45, 0x67, 0xFA, 0x01, 0xFF,
    0xEF, 6, 0x08, 0x08, 0x08, 0x45, 0x3F, 0x54,

    // Back to the user command set, then sleep out.
    0xFF, 5, 0x77, 0x01, 0x00, 0x00, 0x00,
    0x11, 0};

static constexpr uint8_t kInitAfterSleepOut[] = {
    // 0x66 = 18 bits/pixel. That is not a typo and it must not be changed to
    // a 565 value: the ESP drives 16 lines into an 18-bit panel whose R0 and
    // B0 are tied off, so the panel really is running in RGB666 mode.
    0x3A, 1, 0x66,
    0x36, 1, 0x00, // no mirror/flip
    0x35, 1, 0x00, // tearing effect line on, V-blanking only
    0x29, 0};      // display on

} // namespace st7701_2_8c

class ST7701Panel
{
public:
  static constexpr int width = 480;
  static constexpr int height = 480;

  // --- Timing. Porches straight from Waveshare's Display_ST7701.h; do not
  //     substitute values from another ST7701 board.
  static constexpr int hsyncPulseWidth = 8;
  static constexpr int hsyncBackPorch = 10;
  static constexpr int hsyncFrontPorch = 50;
  static constexpr int vsyncPulseWidth = 2;
  static constexpr int vsyncBackPorch = 18;
  static constexpr int vsyncFrontPorch = 8;

  // The pixel clock is a THROUGHPUT knob, not just a display setting, and it
  // was costing the decoder more than anything else in this project.
  //
  // The panel is driven from PSRAM through DRAM bounce buffers, and the refill
  // is a CPU memcpy running in an ISR on core 1 -- the same core that decodes.
  // It moves a whole framebuffer every refresh, so its cost is directly
  // proportional to the pixel clock:
  //
  //     total pixels/frame = (480+8+10+50) * (480+2+18+8) = 548 * 508 = 278384
  //     30 MHz -> 107.8 Hz -> 460800 B * 107.8 = 49.7 MB/s of memcpy
  //     20 MHz ->  71.8 Hz ->                    33.1 MB/s
  //
  // 107 Hz was buying nothing: the stream is 20-40 fps and the panel is not a
  // gaming monitor. Dropping to 20 MHz hands ~17 MB/s of PSRAM bandwidth and
  // the core time that goes with it back to the decoder.
  //
  // The trade going the other way is presentAtVsync(): a slower refresh means
  // a longer wait for the next blanking interval (13.9 ms at 20 MHz against
  // 9.3 ms at 30 MHz). Below ~16 MHz the panel also starts to flicker. 20 MHz
  // is the middle of that range; retune it here and nothing else changes.
  static constexpr int pixelClockHz = 20 * 1000 * 1000;

  static constexpr int totalPixelsPerFrame =
      (width + hsyncPulseWidth + hsyncBackPorch + hsyncFrontPorch) *
      (height + vsyncPulseWidth + vsyncBackPorch + vsyncFrontPorch);

  /// Panel refresh in Hz, from the timings above. Reported in the STAT line so
  /// a retune shows up in the telemetry instead of having to be remembered.
  static constexpr int refreshHz = pixelClockHz / totalPixelsPerFrame;

  // --- I2C (shared with the RTC and IMU, which we don't touch here).
  static constexpr int pinSda = 15;
  static constexpr int pinScl = 7;

  // --- 3-wire SPI to the ST7701S. Used once, for the init sequence only.
  static constexpr int pinLcdSclk = 2; // LCD_SCL
  static constexpr int pinLcdMosi = 1; // LCD_SDA

  static constexpr int pinBacklight = 6;

  // --- TCA9554 expander. The wiki numbers its pins EXIO1..EXIO8, one-based,
  //     so EXIO1 is bit 0 of the register.
  static constexpr uint8_t expanderAddress = 0x20;
  static constexpr uint8_t expanderOutputReg = 0x01;
  static constexpr uint8_t expanderConfigReg = 0x03;
  static constexpr uint8_t exioLcdReset = 1 << 0;   // EXIO1, active low
  static constexpr uint8_t exioTouchReset = 1 << 1; // EXIO2, active low
  static constexpr uint8_t exioLcdCs = 1 << 2;      // EXIO3, active low

  /// Brings up the expander, the ST7701S and the RGB panel, in that order.
  /// Returns false if the expander stopped acknowledging on I2C, if the RGB
  /// panel could not be created (almost always PSRAM), or if the framebuffer
  /// could not be retrieved.
  bool begin()
  {
    if (!resetAndSendInitSequence()) { return false; }
    if (!createRgbPanel()) { return false; }

#if BACKLIGHT_PWM
    ledcAttach(pinBacklight, 20000, 10);
    setBrightness(100);
#else
    // Straight GPIO, no LEDC: full brightness, no dimming.
    pinMode(pinBacklight, OUTPUT);
    digitalWrite(pinBacklight, HIGH);
#endif
    return true;
  }

  /// The back buffer: width * height RGB565 pixels, native little-endian, in
  /// PSRAM. Draw here, then call swapBuffers(). Null before a successful
  /// begin().
  ///
  /// This is NOT the buffer being scanned out -- that is the point. Drawing
  /// into the live buffer tears whenever the drawing takes longer than one
  /// refresh, and a JPEG decode takes several.
  uint16_t *frameBuffer() const { return _backBuffer; }

  /// swapBuffers(), but timed so the switch lands in the vertical blanking
  /// interval. This is the fix for the tear line across the middle of the
  /// image, and on this panel it is very nearly free.
  ///
  /// The tear comes from swapBuffers() switching which framebuffer the bounce
  /// refill reads while the scan is somewhere in the middle of it: everything
  /// above that point is the old frame, everything below is the new one.
  /// Waiting for VSYNC first is not enough on its own to be interesting -- the
  /// question is whether the switch fits in the gap before pixels start.
  ///
  /// It fits with room to spare. After the VSYNC edge the panel clocks out
  /// vsync_pulse_width + vsync_back_porch = 20 blank lines before the first
  /// visible pixel:
  ///
  ///     20 lines * 548 pixels / 20 MHz = 548 us
  ///
  /// against an esp_lcd_panel_draw_bitmap() that is a handful of register
  /// writes. So the switch completes inside the blanking interval and the
  /// panel scans the new buffer from its very first line -- no tear, not a
  /// thin one at the top.
  ///
  /// Costs up to one refresh period of waiting (13.9 ms at 20 MHz, ~7 ms on
  /// average). That is real, and it is why this is worth measuring rather than
  /// assuming: see swap_us in the STAT line.
  ///
  /// Returns false if the panel is not refreshing, having swapped anyway --
  /// a stale image is a worse failure than a torn one.
  bool presentAtVsync(uint32_t timeoutMs = 100)
  {
    const bool synced = waitForVsync(timeoutMs);
    return swapBuffers() && synced;
  }

  /// Makes the back buffer visible and hands back the old front buffer to draw
  /// into. This is a pointer swap inside the driver, not a copy.
  ///
  /// Switches immediately, wherever the scan happens to be, so this tears
  /// unless it is called during blanking -- prefer presentAtVsync().
  ///
  /// The new back buffer holds the frame from two swaps ago, so anything that
  /// does not repaint every pixel has to account for that.
  bool swapBuffers()
  {
    if (esp_lcd_panel_draw_bitmap(_panel, 0, 0, width, height, _backBuffer) != ESP_OK)
    {
      return false;
    }
    uint16_t *previous = _backBuffer;
    _backBuffer = _frontBuffer;
    _frontBuffer = previous;
    return true;
  }

  /// 0..100. No-op unless BACKLIGHT_PWM is 1.
  void setBrightness(uint8_t percent)
  {
#if BACKLIGHT_PWM
    if (percent > 100) { percent = 100; }
    ledcWrite(pinBacklight, (percent * 1023) / 100);
#else
    (void)percent;
#endif
  }

  /// Sends one argument-less ST7701S command, e.g. 0x28 display off / 0x29
  /// display on. Useful as a liveness check: if the screen does not react to
  /// those two, nothing we send over the 3-wire SPI reaches the panel.
  bool sendCommand(uint8_t command)
  {
    if (!setExpanderPin(exioLcdCs, false)) { return false; }
    delay(1);
    writeSpi9(false, command);
    delay(1);
    return setExpanderPin(exioLcdCs, true);
  }

  /// Blocks until the panel finishes a frame, i.e. until the scan is back at
  /// the top and the vertical blanking interval has begun.
  ///
  /// Returns immediately at the VSYNC edge, which leaves the caller the 548 us
  /// of blanking described in presentAtVsync() before the first visible pixel
  /// is clocked out. That window is the only safe place to change what the
  /// panel is scanning.
  ///
  /// Returns false on timeout, which means the panel is not refreshing.
  bool waitForVsync(uint32_t timeoutMs = 100)
  {
    if (_vsyncSemaphore == nullptr) { return false; }
    // Drop a VSYNC that fired while we were drawing: it is already stale.
    xSemaphoreTake(_vsyncSemaphore, 0);
    return xSemaphoreTake(_vsyncSemaphore, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
  }

  esp_lcd_panel_handle_t handle() const { return _panel; }

private:
  esp_lcd_panel_handle_t _panel = nullptr;
  uint16_t *_backBuffer = nullptr;  // being drawn into
  uint16_t *_frontBuffer = nullptr; // being scanned out
  SemaphoreHandle_t _vsyncSemaphore = nullptr;
  uint8_t _expanderOutputs = 0xFF; // mirrors the chip's power-on state

  bool resetAndSendInitSequence()
  {
    Wire.begin(pinSda, pinScl, 400000);

    // Drive EXIO1..EXIO3, leave the rest as inputs. On the TCA9554 a config
    // bit of 1 means input, and the output register powers up as 0xFF, so the
    // three lines we take over start out high = reset released, CS idle.
    if (!writeExpander(expanderConfigReg,
                       static_cast<uint8_t>(~(exioLcdReset | exioTouchReset | exioLcdCs))))
    {
      return false;
    }

    // Reset pulse (Waveshare: 10 ms low, 50 ms to settle).
    if (!setExpanderPin(exioLcdReset, false)) { return false; }
    delay(10);
    if (!setExpanderPin(exioLcdReset, true)) { return false; }
    delay(50);

    pinMode(pinLcdSclk, OUTPUT);
    pinMode(pinLcdMosi, OUTPUT);
    digitalWrite(pinLcdSclk, LOW); // SPI mode 0: clock idles low

    // Chip select stays asserted for the whole sequence, as Waveshare does.
    if (!setExpanderPin(exioLcdCs, false)) { return false; }
    delay(10);

    sendCommandTable(st7701_2_8c::kInitBeforeSleepOut,
                     sizeof(st7701_2_8c::kInitBeforeSleepOut));
    delay(120); // mandatory settling time after sleep-out (0x11)
    sendCommandTable(st7701_2_8c::kInitAfterSleepOut,
                     sizeof(st7701_2_8c::kInitAfterSleepOut));

    if (!setExpanderPin(exioLcdCs, true)) { return false; }
    delay(10);

    return true;
  }

  bool createRgbPanel()
  {
    esp_lcd_rgb_panel_config_t cfg = {};
    cfg.clk_src = LCD_CLK_SRC_PLL240M;

    cfg.timings.pclk_hz = pixelClockHz;
    cfg.timings.h_res = width;
    cfg.timings.v_res = height;
    cfg.timings.hsync_pulse_width = hsyncPulseWidth;
    cfg.timings.hsync_back_porch = hsyncBackPorch;
    cfg.timings.hsync_front_porch = hsyncFrontPorch;
    cfg.timings.vsync_pulse_width = vsyncPulseWidth;
    cfg.timings.vsync_back_porch = vsyncBackPorch;
    cfg.timings.vsync_front_porch = vsyncFrontPorch;
    cfg.timings.flags.pclk_active_neg = 0; // data latched on the rising edge

    cfg.data_width = 16;
    cfg.bits_per_pixel = 16;
    // Two framebuffers, 460 KB each in PSRAM. The driver swaps which one it
    // scans out, so a decode that spans several refreshes never appears
    // half-finished on the glass.
    cfg.num_fbs = 2;
    // Two DRAM bounce buffers. This is what makes these clock rates possible:
    // the driver refills them from PSRAM instead of having DMA stream PSRAM
    // live. Set it to 0 and the image drifts and tears.
    //
    // The refill is also the single largest background load on core 1 -- see
    // the pixelClockHz comment for what it costs and why 30 MHz was too fast.
    //
    // 480 * 480 must be an even multiple of the size (230400 / 9600 = 24).
    // Waveshare ships 10 lines; 20 doubles the slack the refill ISR has before
    // DMA runs dry, which is what shows up as the whole image jumping down for
    // a frame and snapping back. The cost is DRAM: 2 * 20 * 480 * 2 = 38 KB.
    cfg.bounce_buffer_size_px = 20 * width;
    cfg.dma_burst_size = 64;

    cfg.hsync_gpio_num = 38;
    cfg.vsync_gpio_num = 39;
    cfg.de_gpio_num = 40;
    cfg.pclk_gpio_num = 41;
    cfg.disp_gpio_num = -1; // no DISP pin on this board

    // The panel is wired for 18-bit color with the low bit of red and blue
    // left unconnected (the wiki lists R0 and B0 as NC), so these 16 lines are
    // the panel's B1..B5, G0..G5, R1..R5 -- which is the RGB565 bit order the
    // driver expects for data 0..15.
    const int dataPins[16] = {
        5, 45, 48, 47, 21,     // B1..B5
        14, 13, 12, 11, 10, 9, // G0..G5
        46, 3, 8, 18, 17       // R1..R5
    };
    for (int i = 0; i < 16; ++i)
    {
      cfg.data_gpio_nums[i] = dataPins[i];
    }

    cfg.flags.fb_in_psram = 1;
    // The bounce refill is a CPU memcpy out of PSRAM, so by default it drags
    // the whole framebuffer through the data cache every frame and evicts
    // whatever the drawing code was using. Invalidating as it reads keeps the
    // cache for us, at the price of the refill never hitting a warm line --
    // which it never would anyway, 460 KB per frame does not fit in cache.
    cfg.flags.bb_invalidate_cache = 1;

    if (esp_lcd_new_rgb_panel(&cfg, &_panel) != ESP_OK) { return false; }

    // VSYNC is what lets a single-framebuffer setup draw without tearing; see
    // waitForVsync(). Registered before init so no edge is missed.
    _vsyncSemaphore = xSemaphoreCreateBinary();
    if (_vsyncSemaphore == nullptr) { return false; }
    esp_lcd_rgb_panel_event_callbacks_t callbacks = {};
    callbacks.on_vsync = onVsync;
    if (esp_lcd_rgb_panel_register_event_callbacks(_panel, &callbacks, this) != ESP_OK)
    {
      return false;
    }

    if (esp_lcd_panel_reset(_panel) != ESP_OK) { return false; }
    if (esp_lcd_panel_init(_panel) != ESP_OK) { return false; }

    void *front = nullptr;
    void *back = nullptr;
    if (esp_lcd_rgb_panel_get_frame_buffer(_panel, 2, &front, &back) != ESP_OK)
    {
      return false;
    }
    _frontBuffer = static_cast<uint16_t *>(front);
    _backBuffer = static_cast<uint16_t *>(back);

    // Both start as whatever PSRAM happened to contain. Clearing here means a
    // frame that does not cover the whole panel shows black around it rather
    // than uninitialised memory alternating between two buffers.
    if (_frontBuffer != nullptr && _backBuffer != nullptr)
    {
      memset(_frontBuffer, 0, static_cast<size_t>(width) * height * sizeof(uint16_t));
      memset(_backBuffer, 0, static_cast<size_t>(width) * height * sizeof(uint16_t));
    }

    return _frontBuffer != nullptr && _backBuffer != nullptr;
  }

  // Runs in the RGB driver's ISR, so it has to be in IRAM and must not touch
  // anything that could fault on flash. Returns true if a higher priority task
  // was woken, which is how the driver knows to yield.
  static IRAM_ATTR bool onVsync(esp_lcd_panel_handle_t,
                                const esp_lcd_rgb_panel_event_data_t *,
                                void *user)
  {
    auto *self = static_cast<ST7701Panel *>(user);
    BaseType_t higherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(self->_vsyncSemaphore, &higherPriorityTaskWoken);
    return higherPriorityTaskWoken == pdTRUE;
  }

  bool writeExpander(uint8_t reg, uint8_t value)
  {
    Wire.beginTransmission(expanderAddress);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
  }

  // Changes one expander pin without disturbing the other two.
  bool setExpanderPin(uint8_t mask, bool high)
  {
    _expanderOutputs = high ? (_expanderOutputs | mask)
                            : (_expanderOutputs & static_cast<uint8_t>(~mask));
    return writeExpander(expanderOutputReg, _expanderOutputs);
  }

  // 9-bit 3-wire SPI: one D/C bit then 8 data bits, MSB first, sampled on the
  // rising edge. digitalWrite is slow enough (~1 MHz here) that the ST7701S
  // has no timing complaints, and this runs exactly once.
  static void writeSpi9(bool isData, uint8_t value)
  {
    uint16_t frame = (isData ? 0x100 : 0x000) | value;
    for (uint16_t mask = 0x100; mask; mask >>= 1)
    {
      digitalWrite(pinLcdSclk, LOW);
      digitalWrite(pinLcdMosi, (frame & mask) ? HIGH : LOW);
      digitalWrite(pinLcdSclk, HIGH);
    }
  }

  // Entries are packed as: command, argument count, arguments...
  static void sendCommandTable(const uint8_t *table, size_t length)
  {
    for (size_t i = 0; i < length;)
    {
      uint8_t command = table[i++];
      uint8_t count = table[i++];
      writeSpi9(false, command);
      while (count--)
      {
        writeSpi9(true, table[i++]);
      }
    }
  }
};
