// Host test of the GDMA backend's drawing: the reference conversion (reference_draw.h, v0.4.0 verbatim) run on a set
// of panel geometries, rotations, pixel formats and images, from buffers full of pseudo-random control bits (a
// conversion must keep every bit it does not own). Prints a digest of the buffers per case: the witness
// (witness.txt). Each whole frame is also drawn by GdmaFrameWriter from the same buffers: its bytes must be the
// reference's, all of them. Run: make check (compare with the witness), make witness (write it again: only on the
// release the reference stands for).
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "reference_draw.h"
#include "platforms/gdma/gdma_frame_writer.h"

using namespace hub75;

namespace {

uint64_t fnv1a(const std::vector<uint8_t> &bytes) {
  uint64_t hash = 1469598103934665603ULL;
  for (uint8_t byte : bytes) {
    hash ^= byte;
    hash *= 1099511628211ULL;
  }
  return hash;
}

struct Rng {
  uint32_t state;
  uint32_t next() {
    state = state * 1664525u + 1013904223u;
    return state >> 8;
  }
};

struct Geometry {
  const char *name;
  uint16_t panel_width, panel_height, layout_rows, layout_cols;
  Hub75PanelLayout layout;
  Hub75ScanWiring scan_wiring;
};

const Geometry kGeometries[] = {
    {"megazillo 64x32 3x2 zigzag", 64, 32, 2, 3, Hub75PanelLayout::TOP_LEFT_DOWN_ZIGZAG,
     Hub75ScanWiring::STANDARD_TWO_SCAN},
    {"single 64x32", 64, 32, 1, 1, Hub75PanelLayout::HORIZONTAL, Hub75ScanWiring::STANDARD_TWO_SCAN},
    {"chain 64x32 x3", 64, 32, 1, 3, Hub75PanelLayout::HORIZONTAL, Hub75ScanWiring::STANDARD_TWO_SCAN},
    {"single 64x64", 64, 64, 1, 1, Hub75PanelLayout::HORIZONTAL, Hub75ScanWiring::STANDARD_TWO_SCAN},
    {"64x32 2x2 serpentine", 64, 32, 2, 2, Hub75PanelLayout::TOP_LEFT_DOWN, Hub75ScanWiring::STANDARD_TWO_SCAN},
    {"64x32 2x2 bottom-right zigzag", 64, 32, 2, 2, Hub75PanelLayout::BOTTOM_RIGHT_UP_ZIGZAG,
     Hub75ScanWiring::STANDARD_TWO_SCAN},
    {"32x16 1/4 scan", 32, 16, 1, 2, Hub75PanelLayout::HORIZONTAL, Hub75ScanWiring::SCAN_1_4_16PX_FULL},
    {"64x32 1/8 interleaved", 64, 32, 1, 2, Hub75PanelLayout::HORIZONTAL, Hub75ScanWiring::SCAN_1_8_32PX_INTERLEAVED},
};

const Hub75Rotation kRotations[] = {Hub75Rotation::ROTATE_0, Hub75Rotation::ROTATE_90, Hub75Rotation::ROTATE_180,
                                    Hub75Rotation::ROTATE_270};

struct Format {
  const char *name;
  Hub75PixelFormat format;
  Hub75ColorOrder order;
  bool big_endian;
  int stride;
};

const Format kFormats[] = {
    {"RGB888 RGB", Hub75PixelFormat::RGB888, Hub75ColorOrder::RGB, false, 3},
    {"RGB888 BGR", Hub75PixelFormat::RGB888, Hub75ColorOrder::BGR, false, 3},
    {"RGB888_32 BGR", Hub75PixelFormat::RGB888_32, Hub75ColorOrder::BGR, false, 4},
    {"RGB565 BE", Hub75PixelFormat::RGB565, Hub75ColorOrder::RGB, true, 2},
};

// An image of w x h pixels: noise, or a smooth gradient (every level of each channel)
std::vector<uint8_t> image(int w, int h, int stride, bool noise, uint32_t seed) {
  std::vector<uint8_t> pixels(size_t(w) * h * stride);
  Rng rng{seed};
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++)
      for (int c = 0; c < stride; c++)
        pixels[(size_t(y) * w + x) * stride + c] =
            noise ? uint8_t(rng.next()) : uint8_t((x * 255 / (w > 1 ? w - 1 : 1) + y * 7 + c * 85) & 0xFF);
  return pixels;
}

// The whole frame by GdmaFrameWriter, from the same starting bytes as the reference: the slots found as draw_pixels()
// finds them (gdma_dma.cpp builds its map the same way)
bool fast_matches(const Hub75Config &config, const std::vector<uint8_t> &start, const std::vector<uint8_t> &expected,
                  const std::vector<uint8_t> &pixels, uint16_t width, uint16_t height, const Format &f) {
  ReferenceTarget fast(config);
  fast.active() = start;
  const bool identity =
      fast.rotation_ == Hub75Rotation::ROTATE_0 && !fast.needs_layout_remap_ && !fast.needs_scan_remap_;
  GdmaFrameWriter writer;
  const bool built = writer.build(
      fast.rotation_, width, height, fast.num_rows_, fast.dma_width_, fast.bit_depth_, [&](uint16_t x, uint16_t y) {
        return GdmaFrameWriter::slot_of(x, y, identity, fast.num_rows_, [&](uint16_t px, uint16_t py) {
          return ReferenceTarget::transform(px, py, fast.rotation_, fast.needs_layout_remap_, fast.needs_scan_remap_,
                                            fast.layout_, fast.scan_geometry_, fast.panel_width_, fast.panel_height_,
                                            fast.layout_rows_, fast.layout_cols_, fast.virtual_width_,
                                            fast.virtual_height_, fast.dma_width_, fast.num_rows_);
        });
      });
  if (!built || !writer.serves(fast.rotation_, width, height, fast.bit_depth_)) {
    std::fprintf(stderr, "  the writer does not serve this geometry\n");
    return false;
  }
  writer.write(fast.row_buffers_[fast.active_idx_], pixels.data(), f.format, f.order, f.big_endian, fast.lut_);
  const std::vector<uint8_t> &got = fast.active();
  for (size_t i = 0; i < got.size(); i++) {
    if (got[i] != expected[i]) {
      std::fprintf(stderr, "  byte %zu of %zu: 0x%02x, the reference 0x%02x\n", i, got.size(), got[i], expected[i]);
      return false;
    }
  }
  return true;
}

}  // namespace

int main() {
  int failures = 0;
  int cases = 0;
  for (const Geometry &g : kGeometries) {
    for (Hub75Rotation rotation : kRotations) {
      Hub75Config config{};
      config.panel_width = g.panel_width;
      config.panel_height = g.panel_height;
      config.layout_rows = g.layout_rows;
      config.layout_cols = g.layout_cols;
      config.layout = g.layout;
      config.scan_wiring = g.scan_wiring;
      config.rotation = rotation;
      config.double_buffer = true;
      for (const Format &f : kFormats) {
        for (int kind = 0; kind < 3; kind++) {
          ReferenceTarget target(config);
          Rng control{uint32_t(0x5eed0000u + cases)};
          for (uint8_t &byte : target.active())
            byte = uint8_t(control.next());
          const uint64_t before = fnv1a(target.active());
          const std::vector<uint8_t> start = target.active();
          const uint16_t width =
              RotationTransform::get_rotated_width(target.virtual_width_, target.virtual_height_, rotation);
          const uint16_t height =
              RotationTransform::get_rotated_height(target.virtual_width_, target.virtual_height_, rotation);
          // kind 0: the whole display, noise; 1: the whole display, a gradient; 2: a clipped block at an offset
          if (kind < 2) {
            const auto pixels = image(width, height, f.stride, kind == 0, 1234u + cases);
            reference_draw_pixels(target, 0, 0, width, height, pixels.data(), f.format, f.order, f.big_endian);
            if (!fast_matches(config, start, target.active(), pixels, width, height, f)) {
              std::fprintf(stderr, "FAST DIFFERS: %s rot %d %s %s\n", g.name, int(rotation), f.name,
                           kind == 0 ? "noise" : "gradient");
              failures++;
            }
          } else {
            const int w = width / 2 + 7, h = height / 2 + 3;
            const auto pixels = image(w, h, f.stride, true, 99u + cases);
            reference_draw_pixels(target, uint16_t(width - w / 2), uint16_t(height / 3), uint16_t(w), uint16_t(h),
                                  pixels.data(), f.format, f.order, f.big_endian);
          }
          if (fnv1a(target.active()) == before) {
            std::fprintf(stderr, "%s rot %d %s: the drawing changed nothing\n", g.name, int(rotation), f.name);
            return 1;
          }
          std::printf("%-30s rot %3d  %-13s %-8s %016llx\n", g.name, int(rotation), f.name,
                      kind == 0   ? "noise"
                      : kind == 1 ? "gradient"
                                  : "clipped",
                      static_cast<unsigned long long>(fnv1a(target.active())));
          cases++;
        }
      }
    }
  }
  std::fprintf(stderr, "%d cases, %d whole frames of the fast writer differ\n", cases, failures);
  return failures == 0 ? 0 : 1;
}
