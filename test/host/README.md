# Host test of the GDMA drawing

Draws whole frames with `GdmaFrameWriter` (`gdma_frame_writer.h`, the path `draw_pixels` takes for a whole frame) and
with the GDMA backend's `draw_pixels` pixel loop of v0.4.0 (`reference_draw.h`, copied verbatim from `gdma_dma.cpp` by
`make_reference.py`), from the same buffers full of pseudo-random control bits, over panel geometries, layouts, scan
wirings, rotations, pixel formats and images: 256 frames. The writer's bytes must be the loop's, all of them. The CI
runs `make check` (`.github/workflows/host-test.yml`).

```sh
make check     # build and run
```

`make_reference.py` writes `reference_draw.h` again: only on the release it stands for (v0.4.0), since
`draw_pixels` now takes the writer's path for a whole frame. `stubs/` stands in for the few ESP-IDF headers the drawing
code includes.
