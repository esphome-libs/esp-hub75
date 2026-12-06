#!/usr/bin/env python3
"""Writes reference_draw.h: GdmaDma::draw_pixels, verbatim, its members read from a ReferenceTarget (target.h).

Run it on the release the reference stands for (v0.4.0), never on a branch that changed draw_pixels.
"""
import re
import shutil
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[1] / "components/hub75/src/platforms/gdma/gdma_dma.cpp"
MEMBERS = ["row_buffers_", "active_idx_", "virtual_width_", "virtual_height_", "rotation_", "needs_layout_remap_",
           "needs_scan_remap_", "layout_", "scan_geometry_", "panel_width_", "panel_height_", "layout_rows_",
           "layout_cols_", "dma_width_", "num_rows_", "lut_", "bit_depth_", "config_"]


def main():
    lines = SOURCE.read_text().splitlines()
    start = next(i for i, line in enumerate(lines) if line.startswith("HUB75_IRAM void GdmaDma::draw_pixels"))
    end = next(i for i in range(start, len(lines)) if lines[i] == "}")
    text = "\n".join(lines[start + 2:end])  # after the two lines of the signature, before the closing brace
    # The word's bit layout of the GDMA backend, from its enum to its last mask
    bits_start = next(i for i, line in enumerate(lines) if line.startswith("enum HUB75WordBits"))
    bits_end = next(i for i, line in enumerate(lines) if line.startswith("constexpr uint16_t RGB_LOWER_MASK"))
    bits = "\n".join(lines[bits_start:bits_end + 1])
    for member in MEMBERS:
        text = re.sub(r"(?<![\w.])" + member + r"\b", "t." + member, text)
    text = text.replace("transform_coordinate(", "ReferenceTarget::transform(")
    text = text.replace("flush_cache_to_dma(t.active_idx_);", "/* flush_cache_to_dma(active_idx_): no cache here */")
    (HERE / "reference_draw.h").write_text(f"""\
// The reference conversion: GdmaDma::draw_pixels ({SOURCE.name}, lines {start + 1}-{end + 1}), copied verbatim by
// make_reference.py, its members read from a ReferenceTarget, with the backend's word layout (lines
// {bits_start + 1}-{bits_end + 1}). The witness a faster conversion must match word for word. Do not edit: run
// make_reference.py again on the release it stands for.
#pragma once
#include "target.h"

namespace hub75 {{
namespace reference {{

{bits}

}}  // namespace reference

inline void reference_draw_pixels(ReferenceTarget &t, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                                  const uint8_t *buffer, Hub75PixelFormat format, Hub75ColorOrder color_order,
                                  bool big_endian) {{
  using namespace reference;
{text}
}}

}}  // namespace hub75
""")
    # The repository's style (.clang-format, checked by pre-commit): the copy keeps its meaning, not its line breaks
    clang_format = shutil.which("clang-format")
    if clang_format:
        subprocess.run([clang_format, "-i", str(HERE / "reference_draw.h")], check=True)
    else:
        print("clang-format not found: format reference_draw.h before committing it")


if __name__ == "__main__":
    main()
