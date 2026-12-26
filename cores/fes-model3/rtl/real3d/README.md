# Sega Model 3 Step 1.0 Real3D Renderer RTL

Clean-room SystemVerilog implementation of the Sega Model 3 Step 1.0 Real3D
rendering pipeline (geometry, culling, lighting, texturing, immediate-mode
reverse-Z rasterisation, fog, LOS capture, and 4-neighbour checkerboard
translucency resolve).

All RTL in this directory is original and licensed under
`GPL-3.0-or-later`. Supermodel and MAME were used only as behavioural
references; no source code or ROM data is copied or included.

## Modules

| Module | Purpose |
| --- | --- |
| `r3d_pkg.sv` | Shared Step 1.0 types (`r3d_vp_t`, `r3d_tri_t`, `r3d_fp32_op_t`), constants, and ProFloat-16 conversion helper. |
| `r3d_sdpram.sv` | Simple dual-port registered-read RAM primitive (infers Agilex 5 M20K). |
| `r3d_fp32.sv` | Area-folded, 2-stage pipelined IEEE-754 FP32 multi-op ALU (shared ADD/SUB, single 24×24 MUL, Newton-Raphson `RCP`/`RSQRT`, LUT `LOG2`, `ITOF`/`FTOI`/`PF16`/`CMP`). |
| `r3d_tex_upload.sv` | VROM-to-`tex_ram` texture uploader and de-swizzler (8 MiB `tex_ram` byte-enabled writes). |
| `r3d_geom.sv` | Viewport traversal, frustum culling, LOD selection, matrix/traversal stacks, pipelined position and normal transforms, flat/smooth lighting, and near-plane Sutherland-Hodgman clipper. |
| `r3d_tex_cache.sv` | 64 KiB direct-mapped M20K texture cache with 128 hashed 16×16 tiles. Accepts one horizontal pair per clock on hits. |
| `r3d_tex_sample.sv` | All 12 Step 1.0 texture formats, repeat/clamp/mirror wrapping, bilinear/trilinear/micro-texturing, pixel dilation, contour alpha discard, inverted RGB, and `transEdge`. |
| `r3d_raster.sv` | Immediate-mode Q12.8 top-left edge rasteriser, reverse-Z test, perspective-correct interpolation, spotlight/specular/lighting, per-pixel fog, ambient fog rect, LOS capture, and pipelined 4-neighbour scanout resolve. |
| `r3d_top.sv` | Top-level Real3D core integrating uploader, geometry, texture cache, sampler, rasteriser, and a single shared `r3d_fp32` ALU (arbitrated between `u_geom` and `u_rast`). |

## Texture refills

The sampler holds each request until the cache accepts it. It can issue the second row before the first row returns. At a tile boundary or a wrap it fetches the individual texels in order. Telemetry counts one hit or miss per lookup, including a pair served together. Replaying a lookup after refill does not count twice.

The refill port holds `tc_mem_req` and the tile number `{page, y[9:4], x[10:4]}` until row 15 arrives. Each `tc_mem_ack` qualifies one 256-bit row, indexed by `tc_mem_row`. Gaps are allowed. The tag becomes visible only after the final row. Texture uploads still use linear texel addresses and byte enables. Upload completion flushes all tags.

## Rendering and scanout

The geometry engine queues up to 512 triangles in block RAM. A new viewport waits until the previous triangles have drained, including the one being rasterised. This keeps the queue entries independent of viewport state.

At model entry the geometry engine loads the active affine matrix from the matrix stack. Position, texture scale and normal decoding overlap the reads of each polygon. The vertex buffer stores one field per RAM so a shared vertex takes one clock to copy. Three dot products transform the position and normal on successive clocks. The projection stage accepts one vertex per clock and uses a seven-stage reciprocal with the same two Newton iterations as the scalar ALU. Every product and addition rounds independently in the scalar evaluation order. The Quartus build uses registered Agilex FP32 DSP operations. Other builds use the integer FP32 model in `r3d_fp32.sv`.

The rasteriser computes the signed area and its reciprocal alongside integer edge setup. It computes a 40-bit plane for each perspective attribute every three clocks after the pipeline fills. The block-to-float converter splits a signed plane value into two exactly representable 20-bit parts. The sum rounds once to FP32 before an exponent adjustment. The walker skips eight adjacent samples if an edge excludes them and the remaining row is wide enough. When an edge is negative and decreasing and cannot wrap by the end of the row, the rasteriser advances to the next row.

A triangle visits each covered pixel once. The rasteriser issues a depth read alongside perspective correction and joins both results in issue order. Only passing fragments reach the texture sampler. A second queue holds the fragment position and lighting data until the matching filtered colour is available. The walker reserves space before issue and all outstanding writes drain at the triangle boundary, so overlapping triangles still see each other’s depth changes. A framebuffer write that arrives during a depth refill waits for its last beat.

The sampler accepts a request on `req_valid && !busy`. It can accept later samples while earlier ones are in the cache or filter. Each response has one `resp_valid` pulse, in order. The cache keeps one lookup in flight during a miss. The sampler delays its tap number, format and blend weights through the corresponding lookup and result registers. Dilation order and separate rounding of the horizontal, vertical and level blends are preserved.

Frame completion publishes raw colour plus one checkerboard mark per pixel. The scanner can read the previous frame while rendering proceeds. A depth-only clear preserves colour and marks across viewport priorities. On DE25 the scan slot stays fixed until the next scan starts.

`r3d_resolve` takes marked RGBA in display order, left to right and top to bottom. Start with row zero and feed a dummy sample at the end of each row (x = 496), then a dummy row (y = 384) including its dummy sample. Stalls are allowed between any samples. Row zero primes two M20K line buffers. From row one onward each row produces the resolved row above it. The dummy samples supply no colour. The controller waits for the last output pixel before releasing the corresponding Tilegen row.

## Simulation

Focused Verilator testbenches and the C++ golden reference live in
`cores/fes-model3/sim/real3d`:

```sh
cd cores/fes-model3/sim/real3d
make test
```

Targets:
- `ref`: C++ golden software reference across 13 synthetic Step 1.0 scenes (`496×384 @ 57.52 Hz`).
- `lint`: `verilator --lint-only -Wall` across all top modules (0 warnings).
- `test-fp32`: 100k vectors per op (`ADD`/`SUB`/`MUL`/`ITOF` `max_ulp=0`), and back-to-back reciprocal results checked against the scalar unit.
- `test-blk-to-f32` checks continuous conversions, sign, rounding, saturation and underflow against the host integer-to-float conversion.
- `test-tex-upload`: 9 bit-exact upload cases across the full 8 MiB `tex_ram`.
- `test-geom`: 13 synthetic scenes vs golden reference (`ClippedTriRef`), including a strip with shared vertices and changing shading modes and two viewports at the same priority.
- `test-tex-sample`: 29 individual cases and 232 ordered stream samples covering all 12 formats, wrapping, mip/micro, invert, contour, and dilation.
- `test-top`: end-to-end `r3d_top` across all 13 scenes (`bad_px <= 0.5%`, `los=OK`). The synthetic `perf_bench` must fit in 1,738,400 clocks with immediate memory responses. Set `R3D_STALL_DEPTH=1` for independent depth-read and framebuffer-write delays.

Out-of-context Agilex 5 fit results live in
[`cores/fes-model3/fit/real3d/RESULTS.md`](../../fit/real3d/RESULTS.md).
