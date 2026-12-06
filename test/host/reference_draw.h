// The reference conversion: GdmaDma::draw_pixels (gdma_dma.cpp, lines 586-702), copied verbatim by
// make_reference.py, its members read from a ReferenceTarget, with the backend's word layout (lines
// 58-80). The witness a faster conversion must match word for word. Do not edit: run
// make_reference.py again on the release it stands for.
#pragma once
#include "target.h"

namespace hub75 {
namespace reference {

enum HUB75WordBits : uint16_t {
  // RGB data bits
  R1_BIT = 0,  // Upper half red
  G1_BIT = 1,  // Upper half green
  B1_BIT = 2,  // Upper half blue
  R2_BIT = 3,  // Lower half red
  G2_BIT = 4,  // Lower half green
  B2_BIT = 5,  // Lower half blue
  // Bits 6-10: Row address (5-bit field, shifted << 6)
  LAT_BIT = 11,  // Latch signal
  OE_BIT = 12,   // Output Enable (active low)
  // Bits 13-15: Unused
};

// Address field (not individual bits)
constexpr int ADDR_SHIFT = 6;
constexpr uint16_t SM5368_CLK_MASK = 1u << (ADDR_SHIFT + 0);
constexpr uint16_t SM5368_BK_MASK = 1u << (ADDR_SHIFT + 1);
constexpr uint16_t SM5368_DATA_MASK = 1u << (ADDR_SHIFT + 2);

// Combined RGB masks
constexpr uint16_t RGB_UPPER_MASK = (1 << R1_BIT) | (1 << G1_BIT) | (1 << B1_BIT);
constexpr uint16_t RGB_LOWER_MASK = (1 << R2_BIT) | (1 << G2_BIT) | (1 << B2_BIT);

}  // namespace reference

inline void reference_draw_pixels(ReferenceTarget &t, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                                  const uint8_t *buffer, Hub75PixelFormat format, Hub75ColorOrder color_order,
                                  bool big_endian) {
  using namespace reference;
  // Always write to active buffer (CPU drawing buffer)
  RowBitPlaneBuffer *target_buffers = t.row_buffers_[t.active_idx_];

  if (!target_buffers || !buffer) [[unlikely]] {
    return;
  }

  // Calculate rotated dimensions (user-facing coordinates)
  const uint16_t rotated_width = RotationTransform::get_rotated_width(t.virtual_width_, t.virtual_height_, t.rotation_);
  const uint16_t rotated_height =
      RotationTransform::get_rotated_height(t.virtual_width_, t.virtual_height_, t.rotation_);

  // Bounds check against rotated (user-facing) display size
  if (x >= rotated_width || y >= rotated_height) [[unlikely]] {
    return;
  }

  // Source rows stay buffer-width apart however the draw is clipped
  const uint16_t source_width = w;

  // Clip to display bounds
  if (x + w > rotated_width) [[unlikely]] {
    w = rotated_width - x;
  }
  if (y + h > rotated_height) [[unlikely]] {
    h = rotated_height - y;
  }

  // Pre-compute pixel stride for pointer arithmetic (avoids multiply per pixel)
  const size_t pixel_stride = (format == Hub75PixelFormat::RGB888)   ? 3
                              : (format == Hub75PixelFormat::RGB565) ? 2
                                                                     : /* RGB888_32 */ 4;

  const size_t source_row_skip = static_cast<size_t>(source_width - w) * pixel_stride;

  // Check if we can use identity fast path (no coordinate transforms needed)
  const bool identity_transform =
      (t.rotation_ == Hub75Rotation::ROTATE_0) && !t.needs_layout_remap_ && !t.needs_scan_remap_;

  // Pre-compute bit plane stride (bytes between bit planes)
  const size_t bit_plane_stride = t.dma_width_ * 2;

  // Process each pixel
  const uint8_t *pixel_ptr = buffer;
  for (uint16_t dy = 0; dy < h; dy++) {
    for (uint16_t dx = 0; dx < w; dx++) {
      uint16_t px = x + dx;
      uint16_t py = y + dy;
      uint16_t row;
      bool is_lower;

      HUB75_PROFILE_BEGIN();

      // Fast path: identity transform (no rotation, standard layout, standard scan)
      if (identity_transform) {
        // Simple row/half calculation without modulo (subtraction is cheaper)
        if (py < t.num_rows_) {
          row = py;
          is_lower = false;
        } else {
          row = py - t.num_rows_;
          is_lower = true;
        }
      } else {
        // Full coordinate transformation pipeline
        auto transformed =
            ReferenceTarget::transform(px, py, t.rotation_, t.needs_layout_remap_, t.needs_scan_remap_, t.layout_,
                                       t.scan_geometry_, t.panel_width_, t.panel_height_, t.layout_rows_,
                                       t.layout_cols_, t.virtual_width_, t.virtual_height_, t.dma_width_, t.num_rows_);
        px = transformed.x;
        row = transformed.row;
        is_lower = transformed.is_lower;
      }

      HUB75_PROFILE_STAGE(PROFILE_TRANSFORM);

      // Extract RGB888 from pixel format (always_inline will inline the switch)
      uint8_t r8 = 0, g8 = 0, b8 = 0;
      extract_rgb888_from_format(pixel_ptr, 0, format, color_order, big_endian, r8, g8, b8);
      pixel_ptr += pixel_stride;

      HUB75_PROFILE_STAGE(PROFILE_EXTRACT);

      // Apply LUT correction
      const uint16_t r_corrected = t.lut_[r8];
      const uint16_t g_corrected = t.lut_[g8];
      const uint16_t b_corrected = t.lut_[b8];

      HUB75_PROFILE_STAGE(PROFILE_LUT);

      // Branchless bit-plane update using shift+and (avoids ternary branches on Xtensa)
      uint8_t *base_ptr = target_buffers[row].data;
      for (int bit = 0; bit < t.bit_depth_; bit++) {
        uint16_t *buf = (uint16_t *) (base_ptr + (bit * bit_plane_stride));

        // Extract single bits (0 or 1) without branches using shift+and
        const uint16_t r_bit = (r_corrected >> bit) & 1;
        const uint16_t g_bit = (g_corrected >> bit) & 1;
        const uint16_t b_bit = (b_corrected >> bit) & 1;

        uint16_t word = buf[px];
        if (is_lower) {
          word = (word & ~RGB_LOWER_MASK) | (r_bit << R2_BIT) | (g_bit << G2_BIT) | (b_bit << B2_BIT);
        } else {
          word = (word & ~RGB_UPPER_MASK) | (r_bit << R1_BIT) | (g_bit << G1_BIT) | (b_bit << B1_BIT);
        }
        buf[px] = word;
      }

      HUB75_PROFILE_STAGE(PROFILE_BITPLANE);
      HUB75_PROFILE_PIXEL();
    }
    pixel_ptr += source_row_skip;
  }
  if (!t.config_.double_buffer) {
    /* flush_cache_to_dma(active_idx_): no cache here */
  }
}

}  // namespace hub75
