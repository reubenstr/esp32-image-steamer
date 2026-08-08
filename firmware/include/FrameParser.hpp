#pragma once

/*
  Push parser for the JPEG-over-UART frame protocol.

  Feed it whatever bytes arrived, in whatever sizes they arrived in; it calls
  the handler when a frame completes. It holds no opinion about where the bytes
  came from.

  Chunk size is what makes this worth isolating. Frame boundaries fall wherever
  the UART happens to have data, so the header can arrive split across two
  reads, and a payload can arrive in one chunk or in four hundred. Getting that
  wrong desyncs the stream, and a desynced reader that has to rescan cannot
  keep up with a saturated link -- it never recovers on its own.

  The handler must provide:

    uint8_t *beginFrame(size_t length)   buffer for the payload, or nullptr to
                                         reject it before the payload costs it
                                         a slot and a decode window
    void endFrame(size_t length, bool checksumOk)
    void rejectFrame()                   malformed header, no buffer was taken
*/

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "main.h"

template <class Handler>
class FrameParser
{
public:
  explicit FrameParser(Handler &handler) : _handler(handler) {}

  /// True once a header has been seen and the payload is still arriving. The
  /// caller uses this to time out a frame that stopped mid-flight, which would
  /// otherwise hold its buffer forever.
  bool frameInProgress() const { return _state != kSync; }

  void reset()
  {
    _state = kSync;
    _matched = 0;
  }

  void feed(const uint8_t *data, size_t length)
  {
    size_t position = 0;

    while (position < length)
    {
      if (_state == kSync)
      {
        const uint8_t byte = data[position++];
        if (byte == kFrameMagic[_matched])
        {
          if (++_matched == sizeof(kFrameMagic))
          {
            _state = kHeader;
            _headerGot = 0;
          }
        }
        else
        {
          // A mismatch can still start a fresh magic ('J' after 'J'...).
          _matched = (byte == kFrameMagic[0]) ? 1 : 0;
        }
        continue;
      }

      if (_state == kHeader)
      {
        _header[_headerGot++] = data[position++];
        if (_headerGot < sizeof(_header))
        {
          continue;
        }

        _payloadLength = static_cast<size_t>(readLittleEndian32(_header));
        _expected = static_cast<uint16_t>(_header[8]) |
                    static_cast<uint16_t>(static_cast<uint16_t>(_header[9]) << 8);

        _buffer = nullptr;
        if (_payloadLength > 0 && _payloadLength <= kMaxPayloadBytes)
        {
          _buffer = _handler.beginFrame(_payloadLength);
        }
        if (_buffer == nullptr)
        {
          _handler.rejectFrame();
          reset();
          continue;
        }

        _payloadGot = 0;
        _sum = 0;
        _state = kPayload;
        continue;
      }

      // kPayload: copy as much of the remaining chunk as the frame still wants.
      size_t take = length - position;
      if (take > _payloadLength - _payloadGot)
      {
        take = _payloadLength - _payloadGot;
      }

      memcpy(_buffer + _payloadGot, data + position, take);
      // Summed from the source, not from the destination: the destination is
      // PSRAM on the device and reading it back would be the slow way round.
      for (size_t i = 0; i < take; ++i)
      {
        _sum = static_cast<uint16_t>(_sum + data[position + i]);
      }

      position += take;
      _payloadGot += take;

      if (_payloadGot == _payloadLength)
      {
        _handler.endFrame(_payloadLength, _sum == _expected);
        reset();
      }
    }
  }

private:
  enum State
  {
    kSync,
    kHeader,
    kPayload
  };

  static uint32_t readLittleEndian32(const uint8_t *bytes)
  {
    return static_cast<uint32_t>(bytes[0]) |
           (static_cast<uint32_t>(bytes[1]) << 8) |
           (static_cast<uint32_t>(bytes[2]) << 16) |
           (static_cast<uint32_t>(bytes[3]) << 24);
  }

  Handler &_handler;

  State _state = kSync;
  size_t _matched = 0;

  uint8_t _header[kFrameHeaderBytes - sizeof(kFrameMagic)] = {0};
  size_t _headerGot = 0;

  uint8_t *_buffer = nullptr;
  size_t _payloadLength = 0;
  size_t _payloadGot = 0;
  uint16_t _expected = 0;
  uint16_t _sum = 0;
};
