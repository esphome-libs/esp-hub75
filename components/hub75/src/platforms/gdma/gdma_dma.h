// SPDX-FileCopyrightText: 2025 Stuart Parmenter
// SPDX-License-Identifier: MIT
//
// @file gdma_dma.h
// @brief ESP32-S3 LCD_CAM peripheral + GDMA for HUB75
//
// Uses ESP32-S3's LCD_CAM peripheral with direct register access
// and manual GDMA setup for continuous data transfer.

#pragma once

#include "hub75_types.h"
#include "hub75_config.h"
#include "hub75_internal.h"  // For Hub75FramebufferFormat
#include "../platform_dma.h"
#include "gdma_frame_writer.h"
#include <cstddef>
#include <variant>
#include <esp_private/gdma.h>
#include <hal/dma_types.h>

namespace hub75 {

// Forward declaration
class Framebuffer;

/**
 * @brief ESP32-S3 GDMA + LCD_CAM implementation for HUB75
 */
class GdmaDma : public PlatformDma {
 public:
  GdmaDma(const Hub75Config &config);
  ~GdmaDma();

  /**
   * @brief Initialize LCD_CAM peripheral with GDMA
   */
  bool init() override;

  /**
   * @brief Shutdown LCD_CAM and free GDMA resources
   */
  void shutdown() override;

  /**
   * @brief Start DMA transfer (starts once, runs continuously)
   */
  void start_transfer() override;

  /**
   * @brief Stop DMA transfer
   */
  void stop_transfer() override;

  /**
   * @brief Set basis brightness (override base class)
   */
  void set_basis_brightness(uint8_t brightness) override;

  /**
   * @brief Set intensity (override base class)
   */
  void set_intensity(float intensity) override;

  /**
   * @brief Set display rotation (override base class)
   */
  void set_rotation(Hub75Rotation rotation) override;

  /**
   * @brief Resolve clock speed to achievable frequency (160 MHz / N)
   */
  HUB75_CONST uint32_t resolve_actual_clock_speed(Hub75ClockSpeed clock_speed) const;

  // ============================================================================
  // Pixel API (Direct DMA Buffer Writes)
  // ============================================================================

  /**
   * @brief Draw pixels from buffer (bulk operation, writes directly to DMA buffers)
   */
  void draw_pixels(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *buffer, Hub75PixelFormat format,
                   Hub75ColorOrder color_order, bool big_endian) override;

  /**
   * @brief Clear all pixels to black
   */
  void clear() override;

  /**
   * @brief Fill a rectangular region with a solid color
   */
  void fill(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t r, uint8_t g, uint8_t b) override;

  /**
   * @brief Swap front and back buffers (double buffer mode only)
   */
  void flip_buffer() override;

  // ============================================================================
  // Static Helper Functions (Public for compile-time validation)
  // ============================================================================

  /**
   * @brief Calculate BCM transmissions per row for given bit depth and transition bit
   */
  static constexpr int calculate_bcm_transmissions(int bit_depth, int lsb_msb_transition);

  // Per-row buffer structure (holds all bit planes for one row)
  struct RowBitPlaneBuffer {
    uint8_t *data;       // Contiguous buffer: [bit0 pixels][bit1 pixels]...[bitN pixels]
    size_t buffer_size;  // Total size in bytes
  };

 private:
  void configure_lcd_clock();
  void configure_lcd_mode();
  void configure_gpio();

  // Buffer management
  bool allocate_row_buffers();
  bool validate_brightness_config();  // Validate safety margins for brightness OE configuration
  void initialize_blank_buffers();    // Initialize DMA buffers with control bits only
  void initialize_buffer_internal(RowBitPlaneBuffer *buffers);                      // Helper: initialize one buffer set
  void set_brightness_oe();                                                         // Set OE bits for BCM control
  void set_brightness_oe_internal(RowBitPlaneBuffer *buffers, uint8_t brightness);  // Helper: set OE for one buffer
  bool build_descriptor_chain();
  bool build_descriptor_chain_internal(RowBitPlaneBuffer *buffers,
                                       dma_descriptor_t *descriptors);  // Helper: build one chain

  // BCM timing calculation (calculates lsbMsbTransitionBit for OE control)
  void calculate_bcm_timings();

  void flush_cache_to_dma(int buffer_idx);

  size_t total_buffer_bytes_ = 0;  // Cached total buffer size per buffer (computed once, never changes)

  gdma_channel_handle_t dma_chan_;
  const uint8_t bit_depth_;         // Bit depth from config (6, 7, 8, 10, or 12)
  uint8_t lsbMsbTransitionBit_;     // BCM optimization threshold (calculated at init)
  const uint32_t actual_clock_hz_;  // Actual achieved clock frequency after rounding

  // Panel configuration (immutable, cached from config)
  const uint16_t panel_width_;
  const uint16_t panel_height_;
  const uint16_t layout_rows_;
  const uint16_t layout_cols_;
  const uint16_t virtual_width_;   // Visual display width: panel_width * layout_cols
  const uint16_t virtual_height_;  // Visual display height: panel_height * layout_rows
  const uint16_t dma_width_;       // DMA buffer width: panel_width * scan fold * layout_rows * layout_cols

  // Coordinate transformation (immutable, cached from config)
  const ScanGeometry scan_geometry_;
  const Hub75PanelLayout layout_;

  // Optimization flags (immutable, for branch prediction)
  const bool needs_scan_remap_;
  const bool needs_layout_remap_;

  // Display rotation (mutable, can change at runtime)
  Hub75Rotation rotation_;

  const uint16_t num_rows_;  // Computed: panel_height / (2 * scan fold)

  // Double buffering: Array + index architecture
  // [0] = buffer A (always allocated), [1] = buffer B (nullptr if single-buffer mode)
  uint8_t *dma_buffers_[2];            // Raw buffer allocations (single calloc per buffer)
  RowBitPlaneBuffer *row_buffers_[2];  // Metadata arrays pointing into dma_buffers_
  GdmaFrameWriter frame_writer_;       // Whole frames, in the order of the buffers (gdma_frame_writer.h)
  dma_descriptor_t *descriptors_[2];   // Descriptor chains (one per buffer)

  int front_idx_;   // DMA displays buffers[front_idx_]
  int active_idx_;  // CPU draws to buffers[active_idx_]

  size_t descriptor_count_;  // Number of descriptors per chain

  // Brightness control (implementation of base class interface)
  uint8_t basis_brightness_;  // 1-255
  float intensity_;           // 0.0-1.0

  // Pixel pattern cache for consecutive identical pixels optimization
  // Persists across draw_pixels() calls to benefit single-pixel APIs
  uint32_t cached_raw_pixel_ = 0;  // Raw source bytes packed into uint32_t
  uint16_t cached_upper_patterns_[HUB75_BIT_DEPTH] = {0};
  uint16_t cached_lower_patterns_[HUB75_BIT_DEPTH] = {0};
};

}  // namespace hub75
