# Host test of the GDMA drawing

Runs the GDMA backend's `draw_pixels` of v0.4.0 (`reference_draw.h`, copied verbatim from `gdma_dma.cpp` by
`make_reference.py`) on the host, over panel geometries, layouts, scan wirings, rotations, pixel formats and images,
from buffers full of pseudo-random control bits. `witness.txt` holds a digest of the buffers for each of the 384
cases: a faster conversion must give the same words. Every whole frame is also drawn by `GdmaFrameWriter`
(`gdma_frame_writer.h`, the path `draw_pixels` takes for a whole frame) from the same buffers, and its bytes must be
the reference's, all of them. The CI runs `make check` (`.github/workflows/host-test.yml`).

```sh
make check     # build, run, compare with witness.txt
make witness   # write witness.txt again: only on the release the reference stands for
```

`stubs/` stands in for the few ESP-IDF headers the drawing code includes.
