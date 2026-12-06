// What GdmaDma's drawing reads, built on the host from a Hub75Config the way GdmaDma's constructor and
// allocate_row_buffers() build it (gdma_dma.cpp), with the library's own geometry, LUT, remapping and colour helpers.
#pragma once
#include <cstdint>
#include <cstring>
#include <vector>

#include "hub75_types.h"
#include "platforms/platform_dma.h"
#include "color/color_convert.h"
#include "util/drawing_profiler.h"

namespace hub75 {

struct RowBitPlaneBuffer {
  uint8_t *data;
  size_t buffer_size;
};

// PlatformDma::transform_coordinate is a protected static: this class only opens it, it is never made.
struct TransformAccess : PlatformDma {
  using PlatformDma::TransformedCoords;
  using PlatformDma::transform_coordinate;
};

struct ReferenceTarget {
  explicit ReferenceTarget(const Hub75Config &config)
      : config_(config),
        bit_depth_(HUB75_BIT_DEPTH),
        panel_width_(config.panel_width),
        panel_height_(config.panel_height),
        layout_rows_(config.layout_rows),
        layout_cols_(config.layout_cols),
        virtual_width_(config.panel_width * config.layout_cols),
        virtual_height_(config.panel_height * config.layout_rows),
        dma_width_(get_effective_dma_width(config)),
        scan_geometry_(resolve_scan_geometry(config)),
        layout_(config.layout),
        needs_scan_remap_(scan_geometry_.fold != 1),
        needs_layout_remap_(config.layout != Hub75PanelLayout::HORIZONTAL),
        rotation_(config.rotation),
        num_rows_(get_effective_num_rows(config)) {
    std::memcpy(lut_, get_lut(), sizeof(lut_));
    const size_t row_size = size_t(dma_width_) * bit_depth_ * 2;
    for (int i = 0; i < 2; i++) {
      memory_[i].assign(size_t(num_rows_) * row_size, 0);
      rows_[i].resize(num_rows_);
      for (int row = 0; row < num_rows_; row++)
        rows_[i][row] = {memory_[i].data() + row * row_size, row_size};
      row_buffers_[i] = rows_[i].data();
    }
  }

  static TransformAccess::TransformedCoords transform(uint16_t px, uint16_t py, Hub75Rotation rotation,
                                                      bool needs_layout_remap, bool needs_scan_remap,
                                                      Hub75PanelLayout layout, const ScanGeometry &scan_geometry,
                                                      uint16_t panel_width, uint16_t panel_height, uint16_t layout_rows,
                                                      uint16_t layout_cols, uint16_t phys_width, uint16_t phys_height,
                                                      uint16_t dma_width, uint16_t num_rows) {
    return TransformAccess::transform_coordinate(px, py, rotation, needs_layout_remap, needs_scan_remap, layout,
                                                 scan_geometry, panel_width, panel_height, layout_rows, layout_cols,
                                                 phys_width, phys_height, dma_width, num_rows);
  }

  // The active buffer's bytes (all rows, one after the other)
  std::vector<uint8_t> &active() { return memory_[active_idx_]; }

  const Hub75Config &config_;
  int bit_depth_;
  uint16_t panel_width_, panel_height_, layout_rows_, layout_cols_, virtual_width_, virtual_height_, dma_width_;
  ScanGeometry scan_geometry_;
  Hub75PanelLayout layout_;
  bool needs_scan_remap_, needs_layout_remap_;
  Hub75Rotation rotation_;
  uint16_t num_rows_;
  uint16_t lut_[256];
  int active_idx_{0};
  RowBitPlaneBuffer *row_buffers_[2]{};

 private:
  std::vector<uint8_t> memory_[2];
  std::vector<RowBitPlaneBuffer> rows_[2];
};

}  // namespace hub75
