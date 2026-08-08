#pragma once

/*
  Nearest-neighbour scale to fit: the one definition of how a frame that is not
  the panel's size lands on the panel.

  The host picks the frame size and it is not always 480. A smaller frame drawn
  1:1 into the top-left corner leaves the rest of the glass showing whatever
  the back buffer held two frames ago; this stretches it instead, at whatever
  ratio falls out -- 480/320 is 1.5, which is why integer "pixel doubling"
  cannot express it.

  THE RULE, AND WHY IT IS STATED TWICE

  Destination pixel d shows source pixel floor(d * source / destination). That
  is sourcePixel() and it is what a correctness check should compare against.

  But the decoder is not destination-driven: JPEGDEC hands over a block of
  source pixels, so the blit needs the question the other way round. Given
  source pixel s, which destination pixels does it own? That is
  [firstDestination(s), firstDestination(s+1)), and the half-open span is the
  whole point --

    - adjacent blocks cannot overlap, so no pixel is written twice,
    - and no pixel between them is skipped, which matters more than it sounds:
      a gap is not a resampling artefact, it is a hole showing an older frame.

  Rounding to pixel centres instead leaves exactly those holes at non-integer
  ratios, one seam per source pixel where the ratio's fractional part
  accumulates past a whole pixel.
*/

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace scaler
{

/// The source pixel a destination pixel shows.
inline int sourcePixel(int destination, int sourceExtent, int destinationExtent)
{
  return static_cast<int>(
      (static_cast<long long>(destination) * sourceExtent) / destinationExtent);
}

/// The first destination pixel that shows source pixel `source`, i.e.
/// ceil(source * destination / source extent). A source pixel owns
/// [firstDestination(s), firstDestination(s + 1)), which is empty when the
/// image is being scaled down and that source pixel is one of the ones the
/// sampling passes over.
inline int firstDestination(int source, int sourceExtent,
                            int destinationExtent)
{
  return static_cast<int>(
      (static_cast<long long>(source) * destinationExtent + sourceExtent - 1) /
      sourceExtent);
}

/// Fills `map` with the source column for each of `destinationWidth`
/// destination columns.
///
/// A lookup table rather than the multiply-and-divide sourcePixel() does,
/// because this feeds the innermost loop of the entire write path and the
/// table is 960 bytes for this panel. Rebuild it when the source width
/// changes, which is once per run in practice.
inline void buildColumnMap(uint16_t *map, int destinationWidth,
                           int sourceWidth)
{
  for (int destination = 0; destination < destinationWidth; ++destination)
  {
    map[destination] = static_cast<uint16_t>(
        sourcePixel(destination, sourceWidth, destinationWidth));
  }
}

/// Scales one block of source pixels into the destination buffer.
///
/// The block covers source columns [x, x + width) and rows [y, y + rows), and
/// lands on the destination rectangle those map to. `sourceStride` is the
/// pixels between source rows, which is not always `width`: the caller may be
/// handing over a sub-rectangle of a wider staging buffer.
///
/// `columnMap` must be buildColumnMap()'s output for this source width, and
/// `lineBuffer` must hold `destinationWidth` pixels.
///
/// lineBuffer is not an implementation detail, it is the reason this is not
/// slow. The destination is PSRAM, where scattered writes are expensive and
/// sequential ones are not; gathering the resampled row somewhere cheap and
/// handing PSRAM one contiguous memcpy is the same trick as the MCU strip in
/// main.cpp. Destination rows that repeat -- one in three at 320->480 -- are a
/// second memcpy of that same line, with no gather at all.
inline void blit(uint16_t *destination, int destinationWidth,
                 int destinationHeight, const uint16_t *source,
                 size_t sourceStride, int sourceWidth, int sourceHeight, int x,
                 int y, int width, int rows, const uint16_t *columnMap,
                 uint16_t *lineBuffer)
{
  if (destination == nullptr || source == nullptr || columnMap == nullptr ||
      lineBuffer == nullptr || width <= 0 || rows <= 0 || x < 0 || y < 0 ||
      sourceWidth <= 0 || sourceHeight <= 0)
  {
    return;
  }

  const int destinationXStart =
      firstDestination(x, sourceWidth, destinationWidth);
  int destinationXEnd =
      firstDestination(x + width, sourceWidth, destinationWidth);
  if (destinationXEnd > destinationWidth)
  {
    destinationXEnd = destinationWidth;
  }
  const int copyWidth = destinationXEnd - destinationXStart;

  const int destinationYStart =
      firstDestination(y, sourceHeight, destinationHeight);
  int destinationYEnd =
      firstDestination(y + rows, sourceHeight, destinationHeight);
  if (destinationYEnd > destinationHeight)
  {
    destinationYEnd = destinationHeight;
  }

  // Either span can be empty when the source is larger than the destination:
  // that is a block the sampling steps straight over.
  if (copyWidth <= 0 || destinationYStart >= destinationYEnd)
  {
    return;
  }

  const size_t copyBytes = static_cast<size_t>(copyWidth) * sizeof(uint16_t);
  int gathered = -1; // source row currently held in lineBuffer

  for (int destinationY = destinationYStart; destinationY < destinationYEnd;
       ++destinationY)
  {
    int sourceRow =
        sourcePixel(destinationY, sourceHeight, destinationHeight) - y;
    // In range by the span arithmetic above. Clamped anyway: it costs two
    // compares, and the alternative is reading past the staging buffer.
    if (sourceRow < 0)
    {
      sourceRow = 0;
    }
    else if (sourceRow >= rows)
    {
      sourceRow = rows - 1;
    }

    if (sourceRow != gathered)
    {
      const uint16_t *sourceRowPixels =
          source + static_cast<size_t>(sourceRow) * sourceStride;
      for (int column = 0; column < copyWidth; ++column)
      {
        // columnMap holds absolute source columns; the block starts at x.
        lineBuffer[column] =
            sourceRowPixels[columnMap[destinationXStart + column] - x];
      }
      gathered = sourceRow;
    }

    memcpy(destination + static_cast<size_t>(destinationY) * destinationWidth +
               destinationXStart,
           lineBuffer, copyBytes);
  }
}

} // namespace scaler
