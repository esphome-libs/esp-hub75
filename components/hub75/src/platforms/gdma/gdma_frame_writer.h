// SPDX-FileCopyrightText: 2026 DrZoid
// SPDX-License-Identifier: MIT

// @file gdma_frame_writer.h
// @brief Fast whole-frame drawing for the GDMA backend
//
// draw_pixels() places each pixel on its own: a coordinate transform, then one read-modify-write of a 16-bit word per
// bit plane, in the order of the source image, which the panel layout scatters across the DMA buffers. For a whole
// frame this writer does the same work in the order of the buffers instead:
//
//  - a map, built once per geometry and rotation, gives the source pixel of each DMA slot (row, column, upper or
//    lower half), so no transform runs per frame;
//  - both halves of a column are known together: each word is read and written once per bit plane (not twice), two
//    columns at a time, plane after plane, from the start of the buffer to its end;
//  - the bit planes of a pixel come from a 16-entry table that spreads the bits of a nibble into bytes, kept in the
//    object (not in flash, which shares the bus and the cache with PSRAM), with 32-bit arithmetic only;
//  - a row's colour bits are first gathered, already masked, plane by plane and two columns to a 32-bit word: the
//    buffer pass is then a read, a mask and a write per word pair, close to what PSRAM allows (measured on an
//    ESP32-S3: 4.7 ms for a read-modify-write of 96 KB, DMA running).
//
// The words it writes are the ones draw_pixels() writes, bit for bit, control bits included (test/host). Platform-free
// (no ESP-IDF), so that the host test runs it.

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <new>

#include "hub75_types.h"
#include "../../color/color_convert.h"

namespace hub75 {

class GdmaFrameWriter {
 public:
  GdmaFrameWriter() {
    // Bit i of a nibble moved to bit 0 of byte i
    for (uint32_t nibble = 0; nibble < 16; nibble++) {
      uint32_t spread = 0;
      for (int bit = 0; bit < 4; bit++)
        spread |= ((nibble >> bit) & 1u) << (8 * bit);
      spread_[nibble] = spread;
    }
  }

  // Where a pixel lands in the DMA buffers: its column (word) in each bit plane, its row buffer, and which half of
  // the panel (R2/G2/B2 bits rather than R1/G1/B1).
  struct Slot {
    uint16_t column, row;
    bool is_lower;
  };

  // Deepest bit planes served: one byte of a spread value per plane
  static constexpr int MAX_BIT_DEPTH = 8;

  // The Slot of the pixel (x, y) as draw_pixels() finds it: by its shortcut when nothing is rotated or remapped
  // (`identity`), by the full transform otherwise (transform(x, y) -> PlatformDma::TransformedCoords).
  template<typename Transform>
  static Slot slot_of(uint16_t x, uint16_t y, bool identity, uint16_t num_rows, Transform transform) {
    if (identity) {
      return y < num_rows ? Slot{.column = x, .row = y, .is_lower = false}
                          : Slot{.column = x, .row = uint16_t(y - num_rows), .is_lower = true};
    }
    const auto coords = transform(x, y);
    return {.column = coords.x, .row = coords.row, .is_lower = coords.is_lower};
  }

  // Builds the map for a frame of width x height pixels; slot_of(x, y) returns the Slot of a pixel, as draw_pixels()
  // computes it. False (and nothing served) when this writer cannot serve the geometry: then draw_pixels() keeps
  // its own way.
  template<typename SlotOf>
  bool build(Hub75Rotation rotation, uint16_t width, uint16_t height, uint16_t num_rows, uint16_t dma_width,
             int bit_depth, SlotOf slot_of) {
    ready_ = false;
    known_ = true;  // tried for this geometry, served or not: not tried again at every frame
    rotation_ = rotation;
    width_ = width;
    height_ = height;
    bit_depth_ = bit_depth;
    if (bit_depth < 1 || bit_depth > MAX_BIT_DEPTH || num_rows == 0 || dma_width == 0 || size_t(width) * height >= NONE)
      return false;
    // Without exceptions (the IDF's default), a failed allocation leaves the writer unready: the pixel loop draws
    const size_t slots = size_t(num_rows) * dma_width * 2;
    map_.reset(new (std::nothrow) uint16_t[slots]);
    values_.reset(new (std::nothrow) uint16_t[size_t(MAX_BIT_DEPTH) * dma_width]);
    masks_.reset(new (std::nothrow) uint16_t[dma_width]);
    if (!map_ || !values_ || !masks_) {
      map_.reset();
      values_.reset();
      masks_.reset();
      return false;
    }
    std::fill(map_.get(), map_.get() + slots, NONE);
    for (uint16_t y = 0; y < height; y++) {
      for (uint16_t x = 0; x < width; x++) {
        const Slot slot = slot_of(x, y);
        if (slot.row >= num_rows || slot.column >= dma_width)
          continue;
        // A later pixel on the same slot replaces an earlier one, as in draw_pixels()
        map_[((size_t(slot.row) * dma_width + slot.column) * 2) + (slot.is_lower ? 1 : 0)] = uint16_t((y * width) + x);
      }
    }
    num_rows_ = num_rows;
    dma_width_ = dma_width;
    ready_ = true;
    return true;
  }

  // Whether build() was called for a frame of that size, rotation and depth (whether it serves it or not)
  bool knows(Hub75Rotation rotation, uint16_t width, uint16_t height, int bit_depth) const {
    return known_ && rotation == rotation_ && width == width_ && height == height_ && bit_depth == bit_depth_;
  }

  // Whether the map serves a frame of that size, rotation and depth
  bool serves(Hub75Rotation rotation, uint16_t width, uint16_t height, int bit_depth) const {
    return ready_ && knows(rotation, width, height, bit_depth);
  }

  // Writes a whole frame (width_ x height_ pixels of `buffer`) into the row buffers: rows[r].data holds bit_depth
  // planes of dma_width 16-bit words. The R1/G1/B1 bits (0-2) and R2/G2/B2 bits (3-5) of each word take the frame's
  // corrected colours (lut); every other bit stays as it is, and so does a half no pixel maps to.
  template<typename RowBuffer>
  void write(RowBuffer *rows, const uint8_t *buffer, Hub75PixelFormat format, Hub75ColorOrder color_order,
             bool big_endian, const uint16_t *lut) {
    // The usual formats with their layout known at compile time; any other through the generic extraction
    if (format == Hub75PixelFormat::RGB888 && color_order == Hub75ColorOrder::BGR) {
      write_rows_(rows, lut, [buffer](uint32_t pixel, uint8_t &r, uint8_t &g, uint8_t &b) {
        extract_rgb888_from_format(buffer, pixel, Hub75PixelFormat::RGB888, Hub75ColorOrder::BGR, false, r, g, b);
      });
    } else if (format == Hub75PixelFormat::RGB888 && color_order == Hub75ColorOrder::RGB) {
      write_rows_(rows, lut, [buffer](uint32_t pixel, uint8_t &r, uint8_t &g, uint8_t &b) {
        extract_rgb888_from_format(buffer, pixel, Hub75PixelFormat::RGB888, Hub75ColorOrder::RGB, false, r, g, b);
      });
    } else {
      write_rows_(rows, lut, [=](uint32_t pixel, uint8_t &r, uint8_t &g, uint8_t &b) {
        extract_rgb888_from_format(buffer, pixel, format, color_order, big_endian, r, g, b);
      });
    }
  }

 private:
  static constexpr uint16_t NONE = 0xFFFF;  // A slot no pixel maps to
  // Two 16-bit words of a buffer at once (the buffers are written as uint16_t elsewhere)
  using WordPair = uint32_t __attribute__((may_alias));

  template<typename RowBuffer, typename Read> void write_rows_(RowBuffer *rows, const uint16_t *lut, Read read) {
    // Locals: the compiler need not reload the members after each store through a byte pointer
    const uint16_t width = dma_width_, num_rows = num_rows_;
    const int depth = bit_depth_;
    const uint32_t *spread = spread_;
    const uint16_t *slot = map_.get();
    uint16_t *values = values_.get();
    uint16_t *masks = masks_.get();
    for (uint16_t row = 0; row < num_rows; row++) {
      // The row's colour bits: for each column, a byte per plane (lo: planes 0-3, hi: planes 4-7), masked by the
      // halves a pixel maps to
      for (uint16_t column = 0; column < width; column++, slot += 2) {
        uint32_t lo = 0, hi = 0, mask = 0;
        for (int half = 0; half < 2; half++) {
          const uint16_t pixel = slot[half];
          if (pixel == NONE)
            continue;
          uint8_t r8 = 0, g8 = 0, b8 = 0;
          read(pixel, r8, g8, b8);
          const uint32_t r = lut[r8] & 0xFF, g = lut[g8] & 0xFF, b = lut[b8] & 0xFF;
          const int shift = 3 * half;
          lo |= (spread[r & 15] | spread[g & 15] << 1 | spread[b & 15] << 2) << shift;
          hi |= (spread[r >> 4] | spread[g >> 4] << 1 | spread[b >> 4] << 2) << shift;
          mask |= 0x07u << shift;
        }
        const uint32_t mask4 = mask * 0x01010101u;
        lo &= mask4;
        hi &= mask4;
        masks[column] = uint16_t(mask);
        uint16_t *value = values + column;
        value[0] = uint16_t(lo & 0xFF);
        value[width] = uint16_t((lo >> 8) & 0xFF);
        value[2 * width] = uint16_t((lo >> 16) & 0xFF);
        value[3 * width] = uint16_t(lo >> 24);
        value[4 * width] = uint16_t(hi & 0xFF);
        value[5 * width] = uint16_t((hi >> 8) & 0xFF);
        value[6 * width] = uint16_t((hi >> 16) & 0xFF);
        value[7 * width] = uint16_t(hi >> 24);
      }
      // Each plane of the row buffer from its start to its end: read, mask, write
      uint8_t *base = rows[row].data;
      for (int bit = 0; bit < depth; bit++) {
        uint16_t *plane = reinterpret_cast<uint16_t *>(base + (size_t(bit) * width * 2));
        const uint16_t *plane_values = values + (size_t(bit) * width);
        uint16_t column = 0;
        if ((width & 1) == 0) {  // two words at a time: the plane and the arrays are 4-byte aligned
          WordPair *words = reinterpret_cast<WordPair *>(plane);
          const WordPair *pair_values = reinterpret_cast<const WordPair *>(plane_values);
          const WordPair *pair_masks = reinterpret_cast<const WordPair *>(masks);
          const uint16_t pairs = width / 2;
          for (uint16_t i = 0; i < pairs; i++)
            words[i] = (words[i] & ~pair_masks[i]) | pair_values[i];
          column = width;
        }
        for (; column < width; column++)
          plane[column] = uint16_t((plane[column] & ~masks[column]) | plane_values[column]);
      }
    }
  }

  bool known_{false}, ready_{false};
  Hub75Rotation rotation_{Hub75Rotation::ROTATE_0};
  uint16_t width_{0}, height_{0}, num_rows_{0}, dma_width_{0};
  int bit_depth_{0};
  uint32_t spread_[16];
  std::unique_ptr<uint16_t[]> map_;     // [row][column][half]: the source pixel, NONE if none
  std::unique_ptr<uint16_t[]> values_;  // [plane][column]: the six colour bits of the current row, masked
  std::unique_ptr<uint16_t[]> masks_;   // [column]: the colour bits a pixel owns in the current row
};

}  // namespace hub75
