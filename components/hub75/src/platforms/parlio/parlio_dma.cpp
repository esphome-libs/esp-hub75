// SPDX-FileCopyrightText: 2025 Stuart Parmenter
// SPDX-License-Identifier: MIT
//
// @file parlio_dma.cpp
// @brief PARLIO implementation for HUB75 (ESP32-P4/C6)
//
// Uses PARLIO TX peripheral with optional clock gating (MSB bit controls PCLK on P4)
// to embed BCM timing directly in buffer data, eliminating descriptor repetition.

#include <sdkconfig.h>
#include <esp_idf_version.h>
#include <soc/soc_caps.h>  // For SOC_PARLIO_SUPPORTED and SOC_PARLIO_TX_CLK_SUPPORT_GATING

// PARLIO backend: ESP32-P4 only (ESP32-C6 uses parlio_stream/parlio_stream_dma.cpp).
// Guarded here because PlatformIO compiles every source under src/.
#ifdef CONFIG_IDF_TARGET_ESP32P4

#include "parlio_dma.h"
#include "../../color/color_convert.h"  // For RGB565 scaling utilities
#include "../../panels/scan_patterns.h"
#include "../../panels/panel_layout.h"
#include <cassert>
#include <cstring>
#include <algorithm>
#include <esp_log.h>
#include <driver/gpio.h>
#include <esp_heap_caps.h>
#include <esp_cache.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static const char *const TAG = "ParlioDma";

// ESP-IDF 5.5.5 and 6.0.1 replaced parlio_tx_unit_config_t::sample_edge with shift_edge.
// The two share a union and their enums are numbered in opposite orders, so a sample
// edge and its opposite shift edge store the same value.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 1) || \
    (ESP_IDF_VERSION_MAJOR == 5 && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 5))
#define HUB75_PARLIO_HAS_SHIFT_EDGE 1
#else
#define HUB75_PARLIO_HAS_SHIFT_EDGE 0
#endif

namespace hub75 {

// Lives in internal RAM because the PARLIO ISR callback may run while the
// flash cache is unavailable.
struct ParlioSwitchContext {
  volatile uint32_t sequence;
};

static HUB75_IRAM bool parlio_buffer_switched_cb(parlio_tx_unit_handle_t tx_unit,
                                                const parlio_tx_buffer_switched_event_data_t *edata, void *user_data) {
  (void) tx_unit;
  (void) edata;
  auto *ctx = static_cast<ParlioSwitchContext *>(user_data);
  if (ctx) {
    // 32-bit aligned store on the RISC-V target is atomic with respect to the
    // drawing task polling it.
    ctx->sequence = ctx->sequence + 1;
  }
  return false;
}

// HUB75 16-bit word layout for PARLIO peripheral
// Bit layout: [CLK|ADDR(5-bit)|LAT|OE|--|--|R1|R2|G1|G2|B1|B2]
enum HUB75WordBits : uint16_t {
  B2_BIT = 0,  // Lower half blue (data_pins[0])
  B1_BIT = 1,  // Upper half blue (data_pins[1])
  G2_BIT = 2,  // Lower half green (data_pins[2])
  G1_BIT = 3,  // Upper half green (data_pins[3])
  R2_BIT = 4,  // Lower half red (data_pins[4])
  R1_BIT = 5,  // Upper half red (data_pins[5])
  // Bits 6-7: Unused
  OE_BIT = 8,
  LAT_BIT = 9,
  // Bits 10-14: Row address (5-bit field, shifted << 10)
  CLK_GATE_BIT =
      15,  // MSB: clock gate control (1=enabled, 0=disabled) - only on chips with SOC_PARLIO_TX_CLK_SUPPORT_GATING
};

// Address field (not individual bits)
constexpr int ADDR_SHIFT = 10;
constexpr uint16_t SM5368_CLK_MASK = 1u << (ADDR_SHIFT + 0);
constexpr uint16_t SM5368_BK_MASK = 1u << (ADDR_SHIFT + 1);
constexpr uint16_t SM5368_DATA_MASK = 1u << (ADDR_SHIFT + 2);

// Combined RGB masks (used for clearing RGB bits in buffers)
constexpr uint16_t RGB_UPPER_MASK = (1 << R1_BIT) | (1 << G1_BIT) | (1 << B1_BIT);
constexpr uint16_t RGB_LOWER_MASK = (1 << R2_BIT) | (1 << G2_BIT) | (1 << B2_BIT);
constexpr uint16_t RGB_MASK = RGB_UPPER_MASK | RGB_LOWER_MASK;  // 0x003F

// Bit clear masks
constexpr uint16_t OE_CLEAR_MASK = ~(1 << OE_BIT);
constexpr uint16_t RGB_CLEAR_MASK = ~RGB_MASK;  // Clear RGB bits 0-5

ParlioDma::ParlioDma(const Hub75Config &config)
    : PlatformDma(config),
      tx_unit_(nullptr),
      bit_depth_(HUB75_BIT_DEPTH),
      lsbMsbTransitionBit_(0),
      actual_clock_hz_(resolve_actual_clock_speed(config.output_clock_speed)),
      panel_width_(config.panel_width),
      panel_height_(config.panel_height),
      layout_rows_(config.layout_rows),
      layout_cols_(config.layout_cols),
      virtual_width_(config.panel_width * config.layout_cols),
      virtual_height_(config.panel_height * config.layout_rows),
      // DMA width: panel_width * fold * layout_rows * layout_cols
      dma_width_(get_effective_dma_width(config)),
      scan_geometry_(resolve_scan_geometry(config)),
      layout_(config.layout),
      needs_scan_remap_(scan_geometry_.fold != 1),
      needs_layout_remap_(config.layout != Hub75PanelLayout::HORIZONTAL),
      rotation_(config.rotation),
      // Row addresses: panel_height / (2 * fold)
      num_rows_(get_effective_num_rows(config)),
      dma_buffers_{nullptr, nullptr},
      row_buffers_{nullptr, nullptr},
      front_idx_(0),
      active_idx_(0),
      is_double_buffered_(false),
      basis_brightness_(config.brightness),
      intensity_(1.0f),
      transfer_started_(false) {
  // Initialize transmit config
  // Note: For four- and eight-scan panels, dma_width_ is multiplied and num_rows_ divided by scan_geometry_.fold
  // to match the physical shift register layout
  transmit_config_.idle_value = 1 << OE_BIT;  // make sure nothing lights up when in idle
  transmit_config_.bitscrambler_program = nullptr;
  transmit_config_.flags.queue_nonblocking = 0;
  transmit_config_.flags.loop_transmission = 1;  // Continuous refresh
}

ParlioDma::~ParlioDma() { ParlioDma::shutdown(); }

bool ParlioDma::init() {
  ESP_LOGI(TAG, "Initializing PARLIO TX peripheral%s...",
#ifdef SOC_PARLIO_TX_CLK_SUPPORT_GATING
           " with clock gating"
#else
           ""
#endif
  );
  ESP_LOGI(TAG, "Panel: %dx%d, Layout: %dx%d, Virtual: %dx%d", panel_width_, panel_height_, layout_cols_, layout_rows_,
           virtual_width_, virtual_height_);
  ESP_LOGI(TAG, "DMA config: %dx%d (width x rows), scan: %s", dma_width_, num_rows_, scan_type_name(scan_geometry_));
  ESP_LOGI(TAG, "Bit depth: %d", bit_depth_);
  ESP_LOGI(TAG, "Row decoder: %s", row_decoder_name(config_.row_decoder));

  // Calculate BCM timings first
  calculate_bcm_timings();

  // Initialize quadratic brightness remapping coefficients
  init_brightness_coeffs(dma_width_, config_.latch_blanking);

  // Adjust LUT for BCM monotonicity (only needed when lsbMsbTransitionBit > 0)
  // With transition=0, BCM weights are always monotonically non-decreasing
#if HUB75_GAMMA_MODE == 1 || HUB75_GAMMA_MODE == 2
  if (lsbMsbTransitionBit_ > 0) {
    int adjusted = adjust_lut_for_bcm(lut_, bit_depth_, lsbMsbTransitionBit_);
    ESP_LOGI(TAG, "Adjusted %d LUT entries for BCM monotonicity (lsbMsbTransitionBit=%d)", adjusted,
             lsbMsbTransitionBit_);
  }
#endif

  // Configure GPIO
  configure_gpio();

  // Configure PARLIO peripheral
  configure_parlio();

  if (!tx_unit_) {
    ESP_LOGE(TAG, "Failed to create PARLIO TX unit");
    return false;
  }

  // Register the buffer-switch callback so flip_buffer() can wait until the
  // DMA engine has actually latched the new front buffer before the old one is
  // reused for drawing.
  switch_ctx_ = static_cast<ParlioSwitchContext *>(
      heap_caps_calloc(1, sizeof(ParlioSwitchContext), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  if (switch_ctx_) {
    parlio_tx_event_callbacks_t cbs = {};
    cbs.on_buffer_switched = parlio_buffer_switched_cb;
    esp_err_t cb_err = parlio_tx_unit_register_event_callbacks(tx_unit_, &cbs, switch_ctx_);
    if (cb_err != ESP_OK) {
      ESP_LOGW(TAG, "Failed to register buffer-switch callback: %s (double-buffer flip will not wait for vblank)",
               esp_err_to_name(cb_err));
      heap_caps_free(switch_ctx_);
      switch_ctx_ = nullptr;
    }
  } else {
    ESP_LOGW(TAG, "Failed to allocate buffer-switch context (double-buffer flip will not wait for vblank)");
  }

  ESP_LOGI(TAG, "PARLIO TX unit created, setting up DMA buffers...");

  // Allocate row buffers with BCM padding
  if (!allocate_row_buffers()) {
    ESP_LOGE(TAG, "Failed to allocate row buffers");
    return false;
  }

  // Initialize buffers with blank data
  initialize_blank_buffers();
  // Set OE bits for BCM control and brightness
  set_brightness_oe();

  // Enable unit BEFORE queuing transactions (required by PARLIO API!)
  ESP_LOGI(TAG, "Enabling PARLIO TX unit...");
  esp_err_t err = parlio_tx_unit_enable(tx_unit_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Failed to enable PARLIO TX unit: %s", esp_err_to_name(err));
    return false;
  }
  ESP_LOGI(TAG, "PARLIO TX unit enabled");

  // Build transaction queue
  if (!build_transaction_queue()) {
    ESP_LOGE(TAG, "Failed to build transaction queue");
    return false;
  }

  ESP_LOGI(TAG, "PARLIO TX initialized successfully with circular DMA");

  return true;
}

void ParlioDma::shutdown() {
  if (transfer_started_) {
    ParlioDma::stop_transfer();
  }

  if (tx_unit_) {
    parlio_tx_unit_disable(tx_unit_);
    parlio_del_tx_unit(tx_unit_);
    tx_unit_ = nullptr;
  }

  if (switch_ctx_) {
    heap_caps_free(switch_ctx_);
    switch_ctx_ = nullptr;
  }

  // Free all allocated resources (using array structure)
  for (int i = 0; i < 2; i++) {
    // Free raw DMA buffers (single allocation per buffer, PSRAM)
    if (dma_buffers_[i]) {
      heap_caps_free(dma_buffers_[i]);
      dma_buffers_[i] = nullptr;
    }

    // Free metadata arrays
    if (row_buffers_[i]) {
      delete[] row_buffers_[i];
      row_buffers_[i] = nullptr;
    }
  }

  ESP_LOGI(TAG, "Shutdown complete");
}

void ParlioDma::configure_parlio() {
  ESP_LOGI(TAG, "Configuring PARLIO TX unit...");

  // Calculate TOTAL buffer size (all rows × all bits) for single-buffer transmission
  // Buffer structure: [pixels (LAT on last pixel)][padding]
  size_t max_buffer_size = 0;
  for (int row = 0; row < num_rows_; row++) {
    for (int bit = 0; bit < bit_depth_; bit++) {
      max_buffer_size += dma_width_ + calculate_bcm_padding(bit);
    }
  }

  // Configure PARLIO TX unit
  // Pin layout: [CLK_GATE(15)|ADDR(14-10)|LAT(9)|OE(8)|--|--|R2(4)|R1(5)|G2(2)|G1(3)|B2(0)|B1(1)]
  // Clock already resolved to nearest 160MHz/N in constructor (no jitter)
  uint32_t requested_hz = static_cast<uint32_t>(config_.output_clock_speed);
  if (actual_clock_hz_ != requested_hz) {
    ESP_LOGI(TAG, "Clock speed %u Hz rounded to %u Hz (160MHz / %u)", (unsigned int) requested_hz,
             (unsigned int) actual_clock_hz_, (unsigned int) (160000000 / actual_clock_hz_));
  }

  parlio_tx_unit_config_t config = {
      .clk_src = PARLIO_CLK_SRC_DEFAULT,
      .clk_in_gpio_num = GPIO_NUM_NC,  // Use internal clock
      .input_clk_src_freq_hz = 0,
      .output_clk_freq_hz = actual_clock_hz_,
      .data_width = 16,  // Full 16-bit width
      .data_gpio_nums =
          {
              (gpio_num_t) config_.pins.b2,   // 0: B2 (lower half blue)
              (gpio_num_t) config_.pins.b1,   // 1: B1 (upper half blue)
              (gpio_num_t) config_.pins.g2,   // 2: G2 (lower half green)
              (gpio_num_t) config_.pins.g1,   // 3: G1 (upper half green)
              (gpio_num_t) config_.pins.r2,   // 4: R2 (lower half red)
              (gpio_num_t) config_.pins.r1,   // 5: R1 (upper half red)
              GPIO_NUM_NC,                    // 6: Unused
              GPIO_NUM_NC,                    // 7: Unused
              (gpio_num_t) config_.pins.oe,   // 8: OE (output enable)
              (gpio_num_t) config_.pins.lat,  // 9: LAT (latch)
              (gpio_num_t) config_.pins.a,    // 10: ADDR_A
              (gpio_num_t) config_.pins.b,    // 11: ADDR_B
              (gpio_num_t) config_.pins.c,    // 12: ADDR_C
              (gpio_num_t) config_.pins.d,    // 13: ADDR_D
              (gpio_num_t) config_.pins.e,    // 14: ADDR_E (5th address bit for 64px tall panels)
              GPIO_NUM_NC                     // 15: CLK_GATE (MSB, data-controlled)
          },
      .clk_out_gpio_num = (gpio_num_t) config_.pins.clk,
      .valid_gpio_num = GPIO_NUM_NC,  // Not using valid signal
      .valid_start_delay = 0,
      .valid_stop_delay = 0,
      .trans_queue_depth = 4,  // Match ESP-IDF example (was: num_rows_ * bit_depth_)
      .max_transfer_size = max_buffer_size * sizeof(uint16_t),
      .dma_burst_size = 0,  // Default
#if HUB75_PARLIO_HAS_SHIFT_EDGE
      // Shift data on the falling edge so the panel samples it on the rising edge
      .shift_edge = config_.clk_phase_inverted ? PARLIO_SHIFT_EDGE_POS : PARLIO_SHIFT_EDGE_NEG,
#else
      .sample_edge = config_.clk_phase_inverted ? PARLIO_SAMPLE_EDGE_NEG : PARLIO_SAMPLE_EDGE_POS,
#endif
      .bit_pack_order = PARLIO_BIT_PACK_ORDER_LSB,  // Explicit LSB to match ESP-IDF example
      .flags = {
#ifdef SOC_PARLIO_TX_CLK_SUPPORT_GATING
          .clk_gate_en = 1,  // Clock gating enabled (MSB controls PCLK)
#else
          .clk_gate_en = 0,  // Clock gating not supported on this chip
#endif
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
          .io_loop_back = 0,
#endif
          .allow_pd = 0,
          .invert_valid_out = 0}};

  esp_err_t err = parlio_new_tx_unit(&config, &tx_unit_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Failed to create PARLIO TX unit: %s", esp_err_to_name(err));
    tx_unit_ = nullptr;
    return;
  }

  ESP_LOGI(TAG, "PARLIO TX unit created successfully");
  ESP_LOGI(TAG, "  Data width: 16 bits, Clock: %.2f MHz (requested %u MHz)", actual_clock_hz_ / 1000000.0f,
           (unsigned int) (requested_hz / 1000000));
#ifdef SOC_PARLIO_TX_CLK_SUPPORT_GATING
  ESP_LOGI(TAG, "  Clock gating: ENABLED (MSB bit controls PCLK)");
#else
  ESP_LOGI(TAG, "  Clock gating: NOT SUPPORTED");
#endif
  ESP_LOGI(TAG, "  Transaction queue depth: %zu", config.trans_queue_depth);
}

HUB75_CONST uint32_t ParlioDma::resolve_actual_clock_speed(Hub75ClockSpeed clock_speed) const {
  // ESP32-P4/C6 PARLIO clock derivation:
  //   Output = PLL_F160M / divider
  //   Constraint: divider >= 2
  //
  // We use integer dividers only - no fractional dividers. Fractional dividers
  // cause clock jitter because the hardware alternates between two integer
  // dividers to approximate the fractional value. With pure integer division
  // from the stable 160 MHz PLL, every clock cycle is identical.
  //
  // The resulting frequencies may not be round numbers (e.g., 160/7 = 22.86 MHz),
  // but this is fine - what matters for signal integrity is that each clock
  // period is exactly the same, not that the frequency is a nice decimal.
  //
  // Available speeds: 32 MHz (div=5), 26.67 MHz (div=6), 22.86 MHz (div=7),
  //                   20 MHz (div=8), 17.78 MHz (div=9), 16 MHz (div=10), ...
  uint32_t requested_hz = static_cast<uint32_t>(clock_speed);
  uint32_t divider = (160000000 + requested_hz / 2) / requested_hz;  // Round to nearest
  return 160000000 / std::max(divider, uint32_t{2});
}

void ParlioDma::configure_gpio() {
  // PARLIO handles GPIO routing internally based on data_gpio_nums
  // We only need to set drive strength for better signal integrity

  gpio_num_t all_pins[] = {(gpio_num_t) config_.pins.r1, (gpio_num_t) config_.pins.g1,  (gpio_num_t) config_.pins.b1,
                           (gpio_num_t) config_.pins.r2, (gpio_num_t) config_.pins.g2,  (gpio_num_t) config_.pins.b2,
                           (gpio_num_t) config_.pins.a,  (gpio_num_t) config_.pins.b,   (gpio_num_t) config_.pins.c,
                           (gpio_num_t) config_.pins.d,  (gpio_num_t) config_.pins.lat, (gpio_num_t) config_.pins.oe,
                           (gpio_num_t) config_.pins.clk};

  for (auto pin : all_pins) {
    if (pin >= 0) {
      gpio_set_drive_capability(pin, GPIO_DRIVE_CAP_3);  // Maximum drive strength
    }
  }

  ESP_LOGI(TAG, "GPIO drive strength configured (max)");
}
void ParlioDma::calculate_bcm_timings() {
  // Calculate base buffer transmission time
  const float buffer_time_us = (dma_width_ * 1000000.0f) / actual_clock_hz_;

  ESP_LOGI(TAG, "Buffer transmission time: %.2f µs (%u pixels @ %lu Hz)", buffer_time_us, dma_width_,
           (unsigned long) actual_clock_hz_);

  // Target refresh rate
  const uint32_t target_hz = config_.min_refresh_rate;

  // Calculate optimal lsbMsbTransitionBit (same algorithm as GDMA)
  lsbMsbTransitionBit_ = 0;
  int actual_hz = 0;

  while (true) {
    // PARLIO encodes BCM in the word length of each bit plane: pixel words
    // plus the per-plane padding returned by calculate_bcm_padding_for().
    // Using only (transmissions * dma_width) ignored the padding, which
    // significantly overestimated the refresh rate and could pick a
    // transition bit whose real refresh was below min_refresh_rate.
    size_t words_per_row = 0;
    for (int bit = 0; bit < bit_depth_; ++bit) {
      words_per_row += dma_width_ + calculate_bcm_padding_for(bit, lsbMsbTransitionBit_);
    }
    const double time_per_frame_us =
        (static_cast<double>(words_per_row) * num_rows_ * 1000000.0) / static_cast<double>(actual_clock_hz_);
    actual_hz = static_cast<int>(1000000.0 / time_per_frame_us);

    ESP_LOGD(TAG, "Testing lsbMsbTransitionBit=%d: %zu words/row, %d Hz", lsbMsbTransitionBit_, words_per_row,
             actual_hz);

    if (actual_hz >= target_hz)
      break;

    if (lsbMsbTransitionBit_ < bit_depth_ - 1) {
      lsbMsbTransitionBit_++;
    } else {
      ESP_LOGW(TAG, "Cannot achieve target %lu Hz, max is %d Hz", (unsigned long) target_hz, actual_hz);
      break;
    }
  }

  ESP_LOGI(TAG, "lsbMsbTransitionBit=%d achieves %d Hz (target %lu Hz)", lsbMsbTransitionBit_, actual_hz,
           (unsigned long) target_hz);

  if (lsbMsbTransitionBit_ > 0) {
    ESP_LOGW(TAG, "Using lsbMsbTransitionBit=%d, lower %d bits show once (reduced color depth for speed)",
             lsbMsbTransitionBit_, lsbMsbTransitionBit_ + 1);
  }
}

size_t ParlioDma::calculate_bcm_padding_for(uint8_t bit_plane, uint8_t transition_bit) const {
  // Calculate padding words to achieve BCM timing
  // On chips with clock gating: padding words have MSB=0 (clock disabled), panel displays during this time
  // On chips without clock gating: padding still needed, BCM timing via buffer length

  const size_t base_padding = config_.latch_blanking;

  // Guard against malformed configs where latch_blanking exceeds the row.
  const size_t base_display = (dma_width_ > base_padding) ? (dma_width_ - base_padding) : 0;

  if (bit_plane <= transition_bit) {
    // LSB bits: give them same padding as first MSB bit (repetitions=1)
    // This provides enough room for smooth brightness control on dark colors
    // Without this, LSB bits have only 2-3 words available, causing severe banding
    return base_padding + base_display;
  }

  // MSB bits: exponential BCM scaling
  // Repetition count from GDMA: (1 << (bit - transition - 1))
  const size_t repetitions = size_t{1} << (bit_plane - transition_bit - 1);

  // Padding = base_padding + (repetitions × base_display)
  // Match GDMA's calculation: scale (dma_width - latch_blanking), not dma_width
  return base_padding + (repetitions * base_display);
}

size_t ParlioDma::calculate_bcm_padding(uint8_t bit_plane) {
  return calculate_bcm_padding_for(bit_plane, lsbMsbTransitionBit_);
}

bool ParlioDma::allocate_row_buffers() {
  // Allocate flat array for all row/bit metadata (num_rows × bit_depth entries)
  size_t buffer_count = num_rows_ * bit_depth_;
  row_buffers_[0] = new BitPlaneBuffer[buffer_count];

  // First pass: calculate sizes for each bit plane and total memory needed
  size_t total_words = 0;
  for (int row = 0; row < num_rows_; row++) {
    for (int bit = 0; bit < bit_depth_; bit++) {
      int idx = (row * bit_depth_) + bit;
      BitPlaneBuffer &bp = row_buffers_[0][idx];

      bp.pixel_words = dma_width_;
      bp.padding_words = calculate_bcm_padding(bit);
      bp.total_words = bp.pixel_words + bp.padding_words;

      total_words += bp.total_words;

      // Log once per bit plane (sizes are identical across all rows)
      if (row == 0) {
        ESP_LOGD(TAG, "Bit %d: %zu pixel words + %zu padding = %zu total (all %d rows)", bit, bp.pixel_words,
                 bp.padding_words, bp.total_words, num_rows_);
      }
    }
  }

  size_t total_bytes = total_words * sizeof(uint16_t);
  total_buffer_bytes_ = total_bytes;  // Cache for flush_cache_to_dma() and build_transaction_queue()

  // Always allocate first buffer (buffer 0)
#if HUB75_EXTERNAL_FRAMEBUFFERS == 1
  static constexpr uint32_t DMA_MEM_CAPS = MALLOC_CAP_DMA | MALLOC_CAP_SPIRAM;
  ESP_LOGI(TAG, "Allocating buffer [0]: %zu bytes for %d rows × %d bits (PSRAM)", total_bytes, num_rows_, bit_depth_);
#else
  // Internal mode is also available on ESP32-P4.
  static constexpr uint32_t DMA_MEM_CAPS = MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL;
  ESP_LOGI(TAG, "Allocating buffer [0]: %zu bytes for %d rows × %d bits (internal RAM)", total_bytes, num_rows_,
           bit_depth_);
#endif
  dma_buffers_[0] = (uint16_t *) heap_caps_calloc(total_words, sizeof(uint16_t), DMA_MEM_CAPS);

  if (!dma_buffers_[0]) {
    ESP_LOGE(TAG, "Failed to allocate %zu bytes of DMA memory for buffer [0]", total_bytes);
    delete[] row_buffers_[0];
    row_buffers_[0] = nullptr;
    return false;
  }

  // Assign pointers within buffer allocation
  uint16_t *current_ptr = dma_buffers_[0];
  for (int row = 0; row < num_rows_; row++) {
    for (int bit = 0; bit < bit_depth_; bit++) {
      int idx = (row * bit_depth_) + bit;
      BitPlaneBuffer &bp = row_buffers_[0][idx];
      bp.data = current_ptr;
      current_ptr += bp.total_words;
    }
  }

  // Set indices for single-buffer mode (both point to buffer 0)
  front_idx_ = 0;
  active_idx_ = 0;

  // Conditionally allocate second buffer for double buffering (buffer 1)
  if (config_.double_buffer) {
    ESP_LOGI(TAG, "Allocating buffer [1]: %zu bytes (double buffering enabled)", total_bytes);
    row_buffers_[1] = new BitPlaneBuffer[buffer_count];
    dma_buffers_[1] = (uint16_t *) heap_caps_calloc(total_words, sizeof(uint16_t), DMA_MEM_CAPS);

    if (!dma_buffers_[1]) {
      ESP_LOGE(TAG, "Failed to allocate %zu bytes of DMA memory for buffer [1]", total_bytes);
      delete[] row_buffers_[1];
      row_buffers_[1] = nullptr;
      // Continue with single buffer mode
      ESP_LOGW(TAG, "Continuing in single-buffer mode");
    } else {
      // Assign pointers within buffer allocation
      current_ptr = dma_buffers_[1];
      for (int row = 0; row < num_rows_; row++) {
        for (int bit = 0; bit < bit_depth_; bit++) {
          int idx = (row * bit_depth_) + bit;
          BitPlaneBuffer &bp = row_buffers_[1][idx];
          bp.pixel_words = dma_width_;
          bp.padding_words = calculate_bcm_padding(bit);
          bp.total_words = bp.pixel_words + bp.padding_words;
          bp.data = current_ptr;
          current_ptr += bp.total_words;
        }
      }
      // Set indices for double-buffer mode (front=0, active=1)
      active_idx_ = 1;
      ESP_LOGI(TAG, "Double buffering: 2 × %zu KB = %zu KB total %s", total_bytes / 1024, (total_bytes * 2) / 1024,
               HUB75_EXTERNAL_FRAMEBUFFERS ? "PSRAM" : "internal RAM");
    }
  }

  // Set double buffer flag based on actual allocation result
  is_double_buffered_ = (dma_buffers_[1] != nullptr);

  ESP_LOGI(TAG, "Successfully allocated row buffers");
  return true;
}

void ParlioDma::start_transfer() {
  if (!tx_unit_ || transfer_started_) {
    return;
  }

  // Unit already enabled in init(), just mark as started
  transfer_started_ = true;
  ESP_LOGI(TAG, "PARLIO transfer marked as started (unit enabled in init)");
}

void ParlioDma::stop_transfer() {
  if (!tx_unit_ || !transfer_started_) {
    return;
  }

  ESP_LOGI(TAG, "Stopping PARLIO transfer");
  parlio_tx_unit_disable(tx_unit_);
  transfer_started_ = false;
}

void ParlioDma::initialize_buffer_internal(BitPlaneBuffer *buffers) {
  for (int row = 0; row < num_rows_; row++) {
    const uint16_t row_addr = row_address_bits(config_.row_decoder, row, num_rows_);
    const bool is_sm5368 = config_.row_decoder == Hub75RowDecoder::SM5368;

    for (int bit = 0; bit < bit_depth_; bit++) {
      int idx = (row * bit_depth_) + bit;
      BitPlaneBuffer &bp = buffers[idx];

      // Row addressing: All bit planes use current row address (no wrap-around)
      //
      // PARLIO's buffer padding provides natural LAT settling time between rows.
      // When transitioning from row 31 → row 0, row 31's final bit plane has
      // ~3,000 padding words (at 20MHz = ~150µs) where address stays at 31,
      // giving the panel's LAT circuit time to settle before row 0 begins.
      //
      // This differs from GDMA/I2S which need row 0, bit 0 to wrap around and
      // use row 31's address because descriptor chains have no padding period.

      // Initialize pixel section (LAT on last pixel)
      for (size_t x = 0; x < bp.pixel_words; x++) {
        uint16_t word = 0;
#ifdef SOC_PARLIO_TX_CLK_SUPPORT_GATING
        word |= (1 << CLK_GATE_BIT);  // MSB=1: enable clock during pixel shift (clock gating)
#endif
        word |= (row_addr << ADDR_SHIFT);  // Row address
        word |= (1 << OE_BIT);             // OE=1 (blanked during shift)

        // LAT pulse on last pixel
        if (x == bp.pixel_words - 1) {
          word |= (1 << LAT_BIT);
        }

        // SM5368 panels use shift-style row selection instead of binary ABCDE address lines.
        // Encode the row pulse at the tail of bit-plane 0's pixel section, alongside LAT.
        if (is_sm5368 && bit == 0 && bp.pixel_words >= 2 && x >= bp.pixel_words - 2) {
          word |= ((row == 0) ? SM5368_DATA_MASK : 0) | SM5368_BK_MASK;
          if (x == bp.pixel_words - 1) {
            word |= SM5368_CLK_MASK;
          }
        }

        // RGB data = 0 (will be set by draw_pixels)
        bp.data[x] = word;
      }

      // Initialize padding section (BCM display time)
      // When clock gating supported: MSB=0 disables clock, panel displays latched data
      // When clock gating NOT supported: padding still needed for BCM timing via buffer length
      for (size_t i = 0; i < bp.padding_words; i++) {
        uint16_t word = 0;                 // MSB=0 always (clock disabled if gating supported, unused otherwise)
        word |= (row_addr << ADDR_SHIFT);  // Row address
        word |= (1 << OE_BIT);             // Default: blanked (will be adjusted by brightness)

        bp.data[bp.pixel_words + i] = word;
      }
    }
  }
}

void ParlioDma::initialize_blank_buffers() {
  if (!row_buffers_[0]) {
    ESP_LOGE(TAG, "Row buffers not allocated");
    return;
  }

  ESP_LOGI(TAG, "Initializing blank DMA buffers%s...",
#ifdef SOC_PARLIO_TX_CLK_SUPPORT_GATING
           " with clock gating"
#else
           ""
#endif
  );

  // Initialize all allocated buffers
  for (auto &row_buffer : row_buffers_) {
    if (row_buffer) {
      initialize_buffer_internal(row_buffer);
    }
  }

  ESP_LOGI(TAG, "Blank buffers initialized%s",
#ifdef SOC_PARLIO_TX_CLK_SUPPORT_GATING
           " (clock gating via MSB)"
#else
           ""
#endif
  );
}

void ParlioDma::set_brightness_oe_internal(BitPlaneBuffer *buffers, uint8_t brightness) {
  // Special case: brightness=0 means fully blanked (display off)
  if (brightness == 0) {
    for (int row = 0; row < num_rows_; row++) {
      for (int bit = 0; bit < bit_depth_; bit++) {
        BitPlaneBuffer &bp = buffers[(row * bit_depth_) + bit];
        // Blank all pixels in padding section: set OE bit HIGH
        for (size_t i = 0; i < bp.padding_words; i++) {
          bp.data[bp.pixel_words + i] |= (1 << OE_BIT);
        }
      }
    }
    return;
  }

  // Quadratic brightness remapping
  //
  // Maps user brightness through a curve anchored at three points:
  //   (1, min_brightness) - floor to preserve BCM color ratios at low brightness
  //   (128, 128) - midpoint preserved so brightness 128 feels like the perceptual midpoint
  //   (255, 255) - maximum unchanged
  //
  // See init_brightness_coeffs() for coefficient calculation.
  const int effective_brightness = remap_brightness(brightness);

  for (int row = 0; row < num_rows_; row++) {
    for (int bit = 0; bit < bit_depth_; bit++) {
      BitPlaneBuffer &bp = buffers[(row * bit_depth_) + bit];

      // For PARLIO with clock gating, brightness is controlled by OE duty cycle
      // in the padding section (where MSB=0 and panel displays)

      if (bp.padding_words == 0) {
        continue;  // No padding, skip
      }

      // CRITICAL: PARLIO Brightness Timing
      //
      // Unlike GDMA (which transmits constant-width buffer with repetitions),
      // PARLIO transmits variable-width padding with NO repetitions.
      //
      // Example bit 7 with 50% brightness:
      //   GDMA: 30 pixels enabled × 32 reps = 960 pixel-clocks (duty cycle 30/61 per transmission)
      //   PARLIO: Must enable 960 words over 1952-word padding (duty cycle 960/1952 = 49.2%)
      //
      // Key insight: Duty cycle must match to achieve same total display time
      // Formula: Scale padding by duty cycle factor (adjusted_base_pixels / base_pixels)

      const int padding_available = bp.padding_words - config_.latch_blanking;

      // PARLIO Hybrid BCM Approach
      //
      // PARLIO differs from GDMA/I2S: BCM timing comes from PADDING SIZE, not descriptor
      // repetitions. Each bit plane has different padding (bit 7 has 32x more than bit 2).
      //
      // This creates a TWO-TIER system:
      //
      // MSB bits (> lsbMsbTransitionBit): Padding size provides BCM weighting
      //   - Bit 7 has 32x more padding than bit 2 → inherently 32x longer display time
      //   - Using rightshift here would DOUBLE-WEIGHT them (padding ratio × OE ratio)
      //   - Solution: Use full padding_available, let padding size control BCM
      //
      // LSB bits (≤ lsbMsbTransitionBit): All have IDENTICAL padding (base_padding)
      //   - Without differentiation, bits 0 and 1 would contribute equally → wrong colors
      //   - Solution: Apply rightshift to reduce max_display for lower bits
      //   - Same formula as GDMA/I2S for these bits
      int max_display;
      if (bit <= lsbMsbTransitionBit_) {
        // LSB bits: identical padding, need rightshift for BCM differentiation
        const int bitplane = bit_depth_ - 1 - bit;
        const int bitshift = (bit_depth_ - lsbMsbTransitionBit_ - 1) >> 1;
        const int rightshift = std::max(bitplane - bitshift - 2, 0);
        max_display = padding_available >> rightshift;
      } else {
        // MSB bits: padding size provides BCM timing, no rightshift needed
        max_display = padding_available;
      }

      // Safety check: ensure we have enough headroom for safety margin
      if (max_display < 2) {
        // Keep all padding blanked (OE=1) since we can't create a safe display window
        for (size_t i = 0; i < bp.padding_words; i++) {
          bp.data[bp.pixel_words + i] |= (1 << OE_BIT);
        }
        continue;
      }

      int display_count = (max_display * effective_brightness) >> 8;

      // Safety net: Hybrid minimum for edge cases (e.g., 12-bit depth, unusual latch_blanking)
      //
      // The brightness floor above should prevent display_count=0 for most cases.
      // This catches edge cases where high rightshift values (at higher bit depths)
      // could still result in display_count=0 for lower bits.
      //
      // Gradually include more bits: at low brightness only MSB gets minimum=1,
      // preserving color ratios for visible bits. As brightness increases, more
      // bits naturally exceed 0 anyway.
      // Formula: min_bit = (bit_depth-1) - (brightness/16)
      //   brightness 1-15:  only bit 7 gets minimum
      //   brightness 16-31: bits 6-7 get minimum
      //   brightness 32-47: bits 5-7 get minimum, etc.
      const int min_bit_for_display = std::max(0, bit_depth_ - 1 - (effective_brightness >> 4));
      if (effective_brightness > 0 && display_count == 0 && bit >= min_bit_for_display) {
        display_count = 1;
      }

      // Safety margin: prevent ghosting by keeping at least 1 pixel blanked
      display_count = std::min(display_count, max_display - 1);

      // Center the display window in padding section
      const size_t start_display = (bp.padding_words - display_count) / 2;
      const size_t end_display = start_display + display_count;

      // Set OE bits in padding section
      for (size_t i = 0; i < bp.padding_words; i++) {
        uint16_t &word = bp.data[bp.pixel_words + i];

        if (i >= start_display && i < end_display) {
          // Display enabled: OE=0
          word &= OE_CLEAR_MASK;
        } else {
          // Blanked: OE=1
          word |= (1 << OE_BIT);
        }
      }

      // CRITICAL: Latch blanking at end of padding
      // Blank last N words to prevent ghosting during row transition
      for (size_t i = 0; i < config_.latch_blanking && i < bp.padding_words; i++) {
        bp.data[bp.pixel_words + bp.padding_words - 1 - i] |= (1 << OE_BIT);
      }
    }
  }
}

void ParlioDma::set_brightness_oe() {
  if (!row_buffers_[0]) {
    ESP_LOGE(TAG, "Row buffers not allocated");
    return;
  }

  // Calculate effective brightness (0-255)
  const uint8_t brightness = (uint8_t) ((float) basis_brightness_ * intensity_);

  ESP_LOGD(TAG, "Setting brightness OE: brightness=%u (basis=%u × intensity=%.2f)", brightness, basis_brightness_,
           intensity_);

  // Update all allocated buffers
  for (int i = 0; i < 2; i++) {
    if (row_buffers_[i]) {
      set_brightness_oe_internal(row_buffers_[i], brightness);
      flush_cache_to_dma(i);
    }
  }

  ESP_LOGD(TAG, "Brightness OE updated");
}

void ParlioDma::flush_cache_to_dma(int buffer_idx) {
#if SOC_CACHE_WRITEBACK_SUPPORTED
  // P4 internal SRAM is cached too; both memory choices need synchronization.
  if (!dma_buffers_[buffer_idx]) {
    return;
  }
  esp_err_t err = esp_cache_msync(dma_buffers_[buffer_idx], total_buffer_bytes_,
                                  ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Cache sync failed: %s", esp_err_to_name(err));
  }
#endif
}

bool ParlioDma::build_transaction_queue() {
  if (!tx_unit_) {
    ESP_LOGE(TAG, "PARLIO TX unit not initialized");
    return false;
  }

  ESP_LOGD(TAG, "Starting loop transmission...");

  // Use cached buffer size (computed once in allocate_row_buffers)
  size_t total_words = total_buffer_bytes_ / sizeof(uint16_t);
  size_t total_bits = total_buffer_bytes_ * 8;  // Convert bytes to bits

  ESP_LOGD(TAG, "Transmitting entire buffer: %zu words (%zu bytes, %zu bits)", total_words, total_buffer_bytes_,
           total_bits);
  ESP_LOGD(TAG, "Buffer start address: %p (front buffer [%d])", dma_buffers_[front_idx_], front_idx_);

  // Start loop transmission with front buffer (ESP-IDF example calls transmit ONCE with loop_transmission=true)
  esp_err_t err = parlio_tx_unit_transmit(tx_unit_, dma_buffers_[front_idx_], total_bits, &transmit_config_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Failed to start loop transmission: %s", esp_err_to_name(err));
    ESP_LOGE(TAG, "  Buffer: %p, bits: %zu", dma_buffers_[front_idx_], total_bits);
    return false;
  }

  ESP_LOGI(TAG, "Loop transmission started successfully");

  return true;
}

void ParlioDma::set_basis_brightness(uint8_t brightness) {
  if (brightness != basis_brightness_) {
    basis_brightness_ = brightness;

    if (brightness == 0) {
      ESP_LOGI(TAG, "Brightness set to 0 (display off)");
    } else {
      ESP_LOGD(TAG, "Basis brightness set to %u", (unsigned) brightness);
    }

    set_brightness_oe();
  }
}

void ParlioDma::set_intensity(float intensity) {
  intensity = std::clamp(intensity, 0.0f, 1.0f);
  if (intensity != intensity_) {
    intensity_ = intensity;
    ESP_LOGD(TAG, "Intensity set to %.2f", intensity);
    set_brightness_oe();
  }
}

void ParlioDma::set_rotation(Hub75Rotation rotation) { rotation_ = rotation; }

HUB75_IRAM void ParlioDma::draw_pixels(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *buffer,
                                       Hub75PixelFormat format, Hub75ColorOrder color_order, bool big_endian) {
  // Always write to active buffer (CPU drawing buffer)
  BitPlaneBuffer *target_buffers = row_buffers_[active_idx_];

  if (!target_buffers || !buffer) [[unlikely]] {
    return;
  }

  // Calculate rotated dimensions (user-facing coordinates)
  const uint16_t rotated_width = RotationTransform::get_rotated_width(virtual_width_, virtual_height_, rotation_);
  const uint16_t rotated_height = RotationTransform::get_rotated_height(virtual_width_, virtual_height_, rotation_);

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
  const bool identity_transform = (rotation_ == Hub75Rotation::ROTATE_0) && !needs_layout_remap_ && !needs_scan_remap_;

  // Fast path for a full-frame RGB565 update with an identity transform.
  //
  // This is the path used by the Matrix virtual/canvas layers on every refresh.
  // Each DMA word contains both halves of a row (upper R1/G1/B1 and lower
  // R2/G2/B2), so both source halves are processed together. Because the fast
  // path rewrites the complete pixel section of every bit plane, the control
  // bits are regenerated from the known row/word layout instead of loading
  // every destination word from PSRAM for a read-modify-write cycle.
  if (identity_transform && format == Hub75PixelFormat::RGB565 && !big_endian && x == 0 && y == 0 &&
      w == virtual_width_ && h == virtual_height_ && w == dma_width_ && h == 2 * num_rows_ &&
      config_.row_decoder != Hub75RowDecoder::SM5368 && ((uintptr_t) buffer & 1u) == 0) {
    uint16_t r_lut[32];
    uint16_t g_lut[64];
    uint16_t b_lut[32];
    for (int i = 0; i < 32; ++i)
      r_lut[i] = lut_[scale_5bit_to_8bit(static_cast<uint8_t>(i))];
    for (int i = 0; i < 64; ++i)
      g_lut[i] = lut_[scale_6bit_to_8bit(static_cast<uint8_t>(i))];
    for (int i = 0; i < 32; ++i)
      b_lut[i] = lut_[scale_5bit_to_8bit(static_cast<uint8_t>(i))];

    const uint16_t *src = reinterpret_cast<const uint16_t *>(buffer);
#ifdef SOC_PARLIO_TX_CLK_SUPPORT_GATING
    const uint16_t clk_gate_bit = (1u << CLK_GATE_BIT);
#else
    const uint16_t clk_gate_bit = 0;
#endif

    for (int row = 0; row < num_rows_; ++row) {
      const uint16_t row_addr = row_address_bits(config_.row_decoder, row, num_rows_);
      const uint16_t ctrl_base = static_cast<uint16_t>((row_addr << ADDR_SHIFT) | (1u << OE_BIT) | clk_gate_bit);
      const int row_base_idx = row * bit_depth_;
      uint16_t *plane_ptrs[HUB75_BIT_DEPTH];
      for (int bit = 0; bit < bit_depth_; ++bit) {
        plane_ptrs[bit] = target_buffers[row_base_idx + bit].data;
      }

      const uint16_t *upper_src = src + static_cast<size_t>(row) * w;
      const uint16_t *lower_src = src + static_cast<size_t>(row + num_rows_) * w;

      for (uint16_t px = 0; px < w; ++px) {
        const uint16_t cu = upper_src[px];
        const uint16_t cl = lower_src[px];

        const uint16_t ru = r_lut[(cu >> 11) & 0x1F];
        const uint16_t gu = g_lut[(cu >> 5) & 0x3F];
        const uint16_t bu = b_lut[cu & 0x1F];
        const uint16_t rl = r_lut[(cl >> 11) & 0x1F];
        const uint16_t gl = g_lut[(cl >> 5) & 0x3F];
        const uint16_t bl = b_lut[cl & 0x1F];

        const uint16_t ctrl =
            static_cast<uint16_t>(ctrl_base | ((px == w - 1) ? (1u << LAT_BIT) : 0u));
        uint16_t mask = 1;
        for (int bit = 0; bit < bit_depth_; ++bit, mask <<= 1) {
          const uint16_t pat = static_cast<uint16_t>(
              ((ru & mask) ? (1u << R1_BIT) : 0u) | ((gu & mask) ? (1u << G1_BIT) : 0u) |
              ((bu & mask) ? (1u << B1_BIT) : 0u) | ((rl & mask) ? (1u << R2_BIT) : 0u) |
              ((gl & mask) ? (1u << G2_BIT) : 0u) | ((bl & mask) ? (1u << B2_BIT) : 0u));
          plane_ptrs[bit][px] = static_cast<uint16_t>(ctrl | pat);
        }
      }
    }

    if (!is_double_buffered_) {
      flush_cache_to_dma(active_idx_);
    }
    return;
  }

  // Process each pixel
  const uint8_t *pixel_ptr = buffer;
  for (uint16_t dy = 0; dy < h; dy++) {
    for (uint16_t dx = 0; dx < w; dx++) {
      uint16_t px = x + dx;
      uint16_t py = y + dy;
      uint16_t row;
      bool is_lower;

      // Fast path: identity transform (no rotation, standard layout, standard scan)
      if (identity_transform) {
        // Simple row/half calculation without modulo (subtraction is cheaper)
        if (py < num_rows_) {
          row = py;
          is_lower = false;
        } else {
          row = py - num_rows_;
          is_lower = true;
        }
      } else {
        // Full coordinate transformation pipeline
        auto transformed = transform_coordinate(px, py, rotation_, needs_layout_remap_, needs_scan_remap_, layout_,
                                                scan_geometry_, panel_width_, panel_height_, layout_rows_, layout_cols_,
                                                virtual_width_, virtual_height_, dma_width_, num_rows_);
        px = transformed.x;
        row = transformed.row;
        is_lower = transformed.is_lower;
      }

      // Extract RGB888 from pixel format (always_inline will inline the switch)
      uint8_t r8 = 0, g8 = 0, b8 = 0;
      extract_rgb888_from_format(pixel_ptr, 0, format, color_order, big_endian, r8, g8, b8);
      pixel_ptr += pixel_stride;

      // Apply LUT correction
      const uint16_t r_corrected = lut_[r8];
      const uint16_t g_corrected = lut_[g8];
      const uint16_t b_corrected = lut_[b8];

      // Pre-compute base index for this row's bit planes
      const int row_base_idx = row * bit_depth_;

      // Branchless bit-plane update using shift+and
      // PARLIO bit layout: [CLK_GATE(15)|ADDR(14-11)|--|LAT(9)|OE(8)|--|--|R2(4)|R1(5)|G2(2)|G1(3)|B2(0)|B1(1)]
      for (int bit = 0; bit < bit_depth_; bit++) {
        BitPlaneBuffer &bp = target_buffers[row_base_idx + bit];

        // Extract single bits (0 or 1) without branches using shift+and
        const uint16_t r_bit = (r_corrected >> bit) & 1;
        const uint16_t g_bit = (g_corrected >> bit) & 1;
        const uint16_t b_bit = (b_corrected >> bit) & 1;

        uint16_t word = bp.data[px];
        if (is_lower) {
          word = (word & ~RGB_LOWER_MASK) | (r_bit << R2_BIT) | (g_bit << G2_BIT) | (b_bit << B2_BIT);
        } else {
          word = (word & ~RGB_UPPER_MASK) | (r_bit << R1_BIT) | (g_bit << G1_BIT) | (b_bit << B1_BIT);
        }
        bp.data[px] = word;
      }
    }
    pixel_ptr += source_row_skip;
  }

  // Flush cache for DMA visibility (if not in double buffer mode)
  // In double buffer mode, flush happens on flip_buffer()
  if (!is_double_buffered_) {
    flush_cache_to_dma(active_idx_);
  }
}

void ParlioDma::clear() {
  // Always write to active buffer (CPU drawing buffer)
  BitPlaneBuffer *target_buffers = row_buffers_[active_idx_];

  if (!target_buffers) {
    return;
  }

  // Clear RGB bits in target buffer (keep control bits)
  // RGB bits are 0-5 in PARLIO layout
  for (int row = 0; row < num_rows_; row++) {
    for (int bit = 0; bit < bit_depth_; bit++) {
      int idx = (row * bit_depth_) + bit;
      BitPlaneBuffer &bp = target_buffers[idx];

      // Clear pixel section only (padding has no RGB data)
      for (size_t x = 0; x < bp.pixel_words; x++) {
        bp.data[x] &= RGB_CLEAR_MASK;
      }
    }
  }

  // Flush cache for DMA visibility (if not in double buffer mode)
  // In double buffer mode, flush happens on flip_buffer()
  if (!is_double_buffered_) {
    flush_cache_to_dma(active_idx_);
  }
}

HUB75_IRAM void ParlioDma::fill(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t r, uint8_t g, uint8_t b) {
  // Always write to active buffer (CPU drawing buffer)
  BitPlaneBuffer *target_buffers = row_buffers_[active_idx_];

  if (!target_buffers) [[unlikely]] {
    return;
  }

  // Calculate rotated dimensions (user-facing coordinates)
  const uint16_t rotated_width = RotationTransform::get_rotated_width(virtual_width_, virtual_height_, rotation_);
  const uint16_t rotated_height = RotationTransform::get_rotated_height(virtual_width_, virtual_height_, rotation_);

  // Bounds check against rotated (user-facing) display size
  if (x >= rotated_width || y >= rotated_height) [[unlikely]] {
    return;
  }

  // Clip to display bounds
  if (x + w > rotated_width) [[unlikely]] {
    w = rotated_width - x;
  }
  if (y + h > rotated_height) [[unlikely]] {
    h = rotated_height - y;
  }

  // Pre-compute LUT-corrected color values (ONCE for entire fill)
  const uint16_t r_corrected = lut_[r];
  const uint16_t g_corrected = lut_[g];
  const uint16_t b_corrected = lut_[b];

  // Pre-compute bit patterns for all bit planes (ONCE for entire fill)
  // PARLIO bit layout: R1=5, R2=4, G1=3, G2=2, B1=1, B2=0
  uint16_t upper_patterns[HUB75_BIT_DEPTH];
  uint16_t lower_patterns[HUB75_BIT_DEPTH];
  for (int bit = 0; bit < bit_depth_; bit++) {
    const uint16_t mask = (1 << bit);
    upper_patterns[bit] = ((r_corrected & mask) ? (1 << R1_BIT) : 0) | ((g_corrected & mask) ? (1 << G1_BIT) : 0) |
                          ((b_corrected & mask) ? (1 << B1_BIT) : 0);
    lower_patterns[bit] = ((r_corrected & mask) ? (1 << R2_BIT) : 0) | ((g_corrected & mask) ? (1 << G2_BIT) : 0) |
                          ((b_corrected & mask) ? (1 << B2_BIT) : 0);
  }

  // Check if we can use identity fast path (no coordinate transforms needed)
  const bool identity_transform = (rotation_ == Hub75Rotation::ROTATE_0) && !needs_layout_remap_ && !needs_scan_remap_;

  // Fill loop
  for (uint16_t dy = 0; dy < h; dy++) {
    for (uint16_t dx = 0; dx < w; dx++) {
      uint16_t px = x + dx;
      uint16_t py = y + dy;
      uint16_t row;
      bool is_lower;

      // Fast path: identity transform (no rotation, standard layout, standard scan)
      if (identity_transform) {
        if (py < num_rows_) {
          row = py;
          is_lower = false;
        } else {
          row = py - num_rows_;
          is_lower = true;
        }
      } else {
        // Full coordinate transformation pipeline
        auto transformed = transform_coordinate(px, py, rotation_, needs_layout_remap_, needs_scan_remap_, layout_,
                                                scan_geometry_, panel_width_, panel_height_, layout_rows_, layout_cols_,
                                                virtual_width_, virtual_height_, dma_width_, num_rows_);
        px = transformed.x;
        row = transformed.row;
        is_lower = transformed.is_lower;
      }

      // Update all bit planes using pre-computed patterns
      const int row_base_idx = row * bit_depth_;
      for (int bit = 0; bit < bit_depth_; bit++) {
        BitPlaneBuffer &bp = target_buffers[row_base_idx + bit];
        uint16_t word = bp.data[px];  // Read existing word (preserves control bits)

        if (is_lower) {
          word = (word & ~RGB_LOWER_MASK) | lower_patterns[bit];
        } else {
          word = (word & ~RGB_UPPER_MASK) | upper_patterns[bit];
        }

        bp.data[px] = word;
      }
    }
  }

  // Flush cache for DMA visibility (if not in double buffer mode)
  // In double buffer mode, flush happens on flip_buffer()
  if (!is_double_buffered_) {
    flush_cache_to_dma(active_idx_);
  }
}

void ParlioDma::flip_buffer() {
  // Single buffer mode: no-op (both indices point to buffer 0)
  if (!row_buffers_[1] || !dma_buffers_[1]) {
    return;
  }

  // Swap indices (front ↔ active)
  std::swap(front_idx_, active_idx_);

  // Queue new front buffer (hardware switches seamlessly after current frame).
  // parlio_tx_unit_transmit() already write-backs the payload to the DMA
  // memory, so an extra full-buffer cache flush here is redundant.
  const uint32_t seq_before = switch_ctx_ ? switch_ctx_->sequence : 0;
  size_t total_bits = total_buffer_bytes_ * 8;
  esp_err_t err = parlio_tx_unit_transmit(tx_unit_, dma_buffers_[front_idx_], total_bits, &transmit_config_);
  if (err != ESP_OK) {
    // The new buffer was not mounted; keep the previous buffer as active so
    // the CPU does not draw into the buffer the DMA is still scanning.
    std::swap(front_idx_, active_idx_);
    ESP_LOGW(TAG, "flip_buffer: Failed to queue buffer: %s", esp_err_to_name(err));
    return;
  }

  // Wait until the DMA engine has actually latched the new front buffer before
  // returning. Without this the CPU starts drawing the next frame into the old
  // front buffer while the display may still be scanning it (tearing / mixed
  // frames), and a second flip could overwrite the mounted link before the
  // pending switch happened.
  if (switch_ctx_ && transfer_started_) {
    const uint64_t frame_us = (static_cast<uint64_t>(total_buffer_bytes_ / sizeof(uint16_t)) * 1000000ull) /
                              static_cast<uint64_t>(actual_clock_hz_);
    const uint32_t timeout_ms = static_cast<uint32_t>(std::max<uint64_t>(20, (frame_us * 3) / 1000));
    const TickType_t start_tick = xTaskGetTickCount();
    const TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);
    while (switch_ctx_->sequence == seq_before) {
      if ((xTaskGetTickCount() - start_tick) >= timeout_ticks) {
        ESP_LOGW(TAG, "flip_buffer: timed out waiting for DMA buffer switch (%u ms)", (unsigned)timeout_ms);
        break;
      }
      vTaskDelay(1);
    }
  }
}

}  // namespace hub75

#endif  // CONFIG_IDF_TARGET_ESP32P4
