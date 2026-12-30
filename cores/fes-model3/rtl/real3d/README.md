# Sega Model 3 Step 1.0 / Step 1.5 Real3D Renderer RTL

Clean-room SystemVerilog implementation of the Sega Model 3 Step 1.0 / Step 1.5
Real3D rendering pipeline (geometry, culling, lighting, texturing, immediate-mode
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
| `r3d_tex_cache.sv` | 64 KiB two-way M20K texture cache with 64 hashed sets of 16×16 tiles. Accepts one 2×2 group per clock on hits. |
| `r3d_tex_sample.sv` | All 12 Step 1.0 texture formats, repeat/clamp/mirror wrapping, bilinear/trilinear/micro-texturing, pixel dilation, contour alpha discard, inverted RGB, and `transEdge`. |
| `r3d_raster.sv` | Immediate-mode top-left edge rasteriser with twelve fractional bits, reverse-Z test, perspective-correct interpolation, spotlight/specular/lighting, per-pixel fog, ambient fog rect, LOS capture, and pipelined 4-neighbour scanout resolve. |
| `r3d_top.sv` | Top-level Real3D core integrating uploader, geometry, texture cache, sampler, rasteriser, and a single shared `r3d_fp32` ALU (arbitrated between `u_geom` and `u_rast`). |

## Texture refills

The sampler keeps the coordinate parity bit and 31 fractional bits. A base level can be 1,024 texels wide. Its filter needs ten bits for the texel, twelve bits for interpolation and a guard bit for rounding. A detail texture can add another factor of 256. Select the seven detail address bits, interpolation bits and guard bit after accounting for the scale on each axis. A rounded weight of 4096 selects the second tap exactly.

Retain alpha as Q12 across horizontal, vertical and level filtering. The rasteriser tests the product of texture and polygon alpha against 1/32 before rounding for colour. An invisible fragment must not hide another surface by writing depth.

Level selection combines two signed Q12 logarithms and rounds once to Q8. Each of the 256 main table entries has 16 subdivisions, with corrections shared between groups of 16 entries. The approximation is monotone and has less than 2.1 Q12 units of error per logarithm for positive normal inputs. Clamp the combined level outside ±32 before narrowing to avoid an exponent wrap. A zero blend weight only fetches the base sample.

The sampler holds each request until the cache accepts it. One lookup can return all four neighbours inside a tile. At tile boundaries or wraps the sampler requests the necessary groups in order. Telemetry counts one hit or miss per lookup. A refill counts once.

Each 256-bit refill row contains 16 texels. The row memory separates even and odd columns. Two 120-bit write ports store the low 15 bits of each texel, and a 16-bit word stores all high bits. The two narrower read ports each select a pair of 15-bit fields. Column parity selects the order, including wrap from column 15 to 0. Both rows are still read in one clock.

A FIFO with 31 usable slots separates tag lookup from data reads. The cache reserves one way for the active fill and can reserve another before it finishes. Subsequent hits enter the FIFO in order. A third miss waits in the lookup stage. Each group of ways records its youngest queued reader. When that reader issues, replacement is safe even if other groups still have taps waiting.

The cache writes the tag when it reserves a way. A lookup to the same set on that edge uses the forwarded tags. A pending reservation blocks reads of its way, including when it reuses the active way. After promotion a tap can read once both requested rows have arrived on earlier clocks. The last tap waits for the fill to commit unless the cache already accepted another lookup.

The bridge can use the next miss address on `tc_mem_next` to fetch ahead. Only the normal request can complete a fill. The cache holds `tc_mem_req` and the tile number `{page, y[9:4], x[10:4]}` until row 15 arrives. On that edge a pending fill takes over and resets the row mask. Each `tc_mem_ack` qualifies one 256-bit row indexed by `tc_mem_row`. Gaps are allowed.

Texture uploads use linear texel addresses and byte enables. The uploader can fetch the next source word while a store is outstanding. It holds each port stable until acknowledgement. Consecutive texels may keep `tex_req` high across an acknowledgement. Completion waits for the last store and flushes all cache tags.

## Rendering and scanout

The spotlight centre is specified in eighths of a pixel. Viewport setup rounds the inverse radius to an integer, capped at eight because even the smallest nonzero offset then reaches the edge. For each passing sample the rasterizer squares the scaled X and Y offsets in eighths, saturating each square at 64. If their sum is below 64, the ellipse weight is exactly (64 − sum) / 64. This is the same result as the FP32 calculation. Outside the ellipse the diffuse spotlight contributes zero and the rasterizer can skip its depth calculation. Samples inside and exceptional extents retain the FP32 depth attenuation. Specular light and spot fog colour remain independent.

The geometry engine keeps the oldest 512 triangles in block RAM. If the rasterizer falls behind, the DE25 memory controller can accept another 8,192 in a private ring in Bank B. An entry holds 1,020 bits. It omits the constant near plane and the ten zero bits in the two aligned texture origins. All vertex data, blend factors and colours retain their original precision.

The front queue and the external ring share a 256-bit serializer. A geometry handshake commits a record on its fourth word. Each of four banks holds the low 240 bits of its word. The high 16 bits from each word share a fifth bank written with the final word. The read port fetches a complete triangle in one cycle. A write to the ring cannot bypass a partially stored triangle. Read bursts cover one record or four aligned records, with room reserved locally for the complete burst. The queue subtracts all unacknowledged writes from its readable prefix. The rasterizer sees the record only when all four words are resident.

The first triangle of a new viewport marks a FIFO position. Geometry keeps the viewport registers stable while it queues that viewport’s triangles. Only the next viewport load waits. At the marker the rasterizer drains the previous triangle and loads the new registers before receiving the marked triangle. The FIFO stores only triangle data.

Within a priority, ordinary geometry precedes the high-priority overlay. Each viewport emits its base polygons and then its decals before the next viewport. A second walk starts at the same child only if this viewport contains a decal for the current overlay. It reuses the viewport and root matrix, restores the colour-table address, and reads any initially shared vertices from the polygon saved at entry. The FIFO preserves that order. Depth clearing and line-of-sight sampling still occur outside the viewport loop.

The geometry engine saves the parent matrix page with the node attributes. A child without a transform inherits that page. A matrix product goes to the current depth, with two separate temporary pages for the viewport and intermediate products during a rotation reset. Returning to the parent restores its page without copying the matrix. Four RAMs hold one row each, so all four elements of a column are available at once. At model entry the geometry engine loads the affine transform in four reads and one return clock.

The right operand RAM has a general page and a translation page. Both read the same bottom row of the first page. Viewport initialization seeds the constant row and the identity basis. Node reads place translation words directly in the last column of the second page. A rotation reset replaces all nine basis elements twice, so it only needs to clear the three offsets once.

The first five frustum clocks scale the culling and blending radii and square the three translation components in the unused matrix multiplier. The adder rounds the sum of the first two squares before adding the third. For a surviving node with a detail table the table read overlaps reciprocal square root. A direct child uses only the last threshold and blend pair. Indexed children need all four pairs. Both the read and the arithmetic must finish before the first comparison.

Position, texture scale and normal decoding overlap the reads of each polygon. The vertex buffer stores one field per RAM so a shared vertex takes one clock to copy. Three dot products transform the position and normal on successive clocks. The projection stage accepts one vertex per clock and uses a seven-stage reciprocal with the same two Newton iterations as the scalar ALU. Every product and addition rounds independently in the scalar evaluation order. The Quartus build uses registered Agilex FP32 DSP operations. Other builds use the integer FP32 model in `r3d_fp32.sv`.

A fully visible quad can prepare the fourth vertex while emitting its first triangle. It holds the projected coordinates and the clip RAM outputs through a FIFO stall. The geometry engine skips a repeated orientation only when all face tests have strictly negative finite results and the opposite orientation would be culled. Clipping reuses the first row of the transform pipeline.

The rasteriser latches the geometry viewport when the first triangle in that viewport leaves the queue. The triangle becomes valid on the next cycle. An ambient or scroll fog fill supplies its own rectangle. A line-of-sight command supplies the coordinates for its priority. Neither command changes the stored geometry viewport. The `fog_los` test draws the same triangle into two disjoint fog rectangles and requires a depth of 0.25 at each centre and zero in both unused priority slots.

Clip the viewport to the visible screen before narrowing its bounds. Its extents are 14 bits. Its Y origin can be negative. Triangles and fog rectangles use the same clipped bounds.

The rasteriser keeps twelve fractional bits of projected position for coverage. A triangle with all three coordinates strictly between adjacent pixel centres on the same axis cannot cover a sample. Ties take the ordinary path. Two signed 27 by 27 products give each edge determinant. Subtract one unit for an edge that excludes ties under the top-left rule. Whole pixel steps add a multiple of 4096 to that value. Keep the upper 42 bits after the bias, advance them by the signed coordinate differences and test the sign.

Attribute planes use FP32 positions for both the first sample and the gradients. Compute the signed area and its reciprocal in the original vertex order alongside integer coverage setup. Reuse the gradient multipliers for one cycle to form the two edge values at the first pixel centre. This saves four setup clocks. The rasteriser computes a 40-bit plane for each perspective attribute every three clocks after the pipeline fills. The block-to-float converter splits a signed plane value into two exactly representable 20-bit parts. The sum rounds once to FP32 before an exponent adjustment.

The walker can skip four or sixteen adjacent samples when a rising edge remains strictly negative at the last skipped pixel. The larger safe step wins. A step past the right bound finishes the row. If that same edge stays negative to the left and decreases on later rows, the next row can start at the advanced column. The walker limits the starting value and both slopes so none of those skipped samples can wrap the signed edge calculation. It updates the saved edge and attribute values together with the starting column. When an edge is negative and decreasing and cannot wrap by the end of the row, the rasteriser advances to the next row.

Inverse W and the face dot product advance with coverage. Five parallel RAMs supply the horizontal, vertical, four-pixel or sixteen-pixel increments for U, V, LOD, shade and view Z one clock later. During setup, the two longer steps use the same write port as the one-pixel increments. The final write can overlap the first write to the next active plane. Setup also calculates the six edge thresholds in sequence. One fewer converter delay keeps these values aligned with the same pixel's reciprocal under backpressure.

The next triangle's inverse W plane starts as soon as the gradient inputs are ready. Its input can repeat while the current walk owns the edge thresholds and plane storage. The next six clocks fill the thresholds for three edges and complete the first plane. Other enabled planes follow every three clocks.

A triangle visits each covered pixel once. The walker rejects layers that cannot write before reserving a depth slot. A texture can only reduce the polygon alpha. In Q12, an alpha below 128 always fails the cutoff. Below 4092 only the selected checkerboard parity can draw, unless a specular highlight can increase the alpha. Both the active walk and the preview use these bounds. The final per-pixel test still handles sampled alpha and highlights.

The walker queues depth addresses in block RAM alongside perspective correction. The depth port drains these addresses independently. It uses the same slot reservations as the fragment queue, so the two results rejoin in issue order. Only passing fragments reach the texture sampler. A second queue with 127 usable slots holds the fragment position and lighting data until the matching filtered colour is available. When the walker reaches the last sample, it can start calculating the next triangle while the first finishes shading. Next-triangle plane and span-threshold conversion waits until no accepted triangle is in setup or active span walk (`state == ST_IDLE || (drawing && !walking)`). The first free slot at the boundary marks the end of the current triangle. Depth reads stop there until the last write completes and the next triangle takes over. The walker resumes at its saved position unless it has already finished that triangle. A new viewport still waits for both the FIFO and rasteriser to drain. A framebuffer write to a conflicting cache set waits for the depth refill. Other sets can still update between refill beats. Only the clamped signed Q12 shade reaches the combiner, so each fragment carries those 14 bits through both queues. The conversion retains the same truncation and sign rules.

For three identical vertex shades, the rasteriser takes the original
shade to Q12 once and omits the shade plane. Selecting it at texture
dispatch keeps it paired with the current triangle while the next
triangle is being prepared. This avoids applying an approximate
reciprocal to a constant before taking its 64th power.

While the next triangle's winding and bounds are prepared, the three
attribute multipliers compute the specular gain. The six-bit gain code
divided by 64 and the factor 64/63 are both exact power-of-two shifts
of the old operands. Multiply in order by the sun intensity and, for
smooth shading, by the shininess factor. Round each product to FP32
before the next operation and use the setup converter for Q12.

For each 16 × 16 block the rasteriser counts the first nonzero writes to cleared depth. The reverse depth comparison can only move depth towards the viewer. A pixel can therefore contribute once between clears. Only pixel writes accepted after the texture, alpha and checkerboard tests count. A single memory holds the count and the smallest upper 12 bits of the positive depths. A count of zero with a positive minimum means all 256 pixels were filled. The stored minimum stays conservative as those pixels get nearer.

The depth port consults this bound only for queued addresses whose depth calculation has already finished. A strict loss gets an ordered rejection without a memory request. Equal prefixes, unavailable bounds, and addresses that reach the port before their depth product all use the original exact read. During the 1,024 clocks after reset or a depth clear the rasteriser clears the table while continuing to render. Missing early contributions only reduces coverage. Fog and line-of-sight reads always reach memory.

The active triangle can also advance four columns without allocating fragments. It uses a bound read two clocks earlier only if the walker was running then and all four samples are in that same block. It requires both checkerboard phases, a constant face test and four covered positions before the end of the row. For each edge, limiting the signed slope to magnitude 2^21 and the starting value to below 2^40 prevents overflow across three steps. A falling edge must also start at least four steps inside. A missing bound costs no extra cycle.

To bound depth before normalisation, let `B` be the positive raw inverse W, `L = B >> 32` and `E` the biased block exponent. The walker requires `B >= 2^31`, `L <= 126`, `E <= 245` and a slope of magnitude at most `2^29`. Each of the four raw values is strictly between zero and `(L + 11/8) * 2^32`, within the signed 40-bit range. The block converter scales by `2^(E - 163)`. Its two 20-bit terms are exact. Including a factor of `1 + 2^-23` at each of their sum, the scale product and the final multiply, either depth scale is below `33 / 2^15`. Underflow to zero can only reduce the result.

The resulting depth is strictly below `(L + 11/8) * (33/32) * 2^(E - 141)`. The lookup selects a margin `m` with `(L + 11/8) * (33/32) < 2^(14 - m)`. For a positive minimum exponent field `F` and `E <= F + m`, all four depths are therefore below `2^(F - 127)`. Every stored depth is at least that large. Uncertain samples still use the ordinary fragment pipeline.

Smooth highlights use an exact lookup of the 8th, 16th, 32nd and 64th
powers of clamped positive Q12 sunlight. The ROM rounds after each
square, as required for the fixed-point result. It packs seven nonzero
fields for each of the 1,024 low-bit addresses. The first colour stage
selects a smooth or flat value and the second applies its gain on the
idle sunlight multiplier. The result contributes to both RGB and alpha.
When a spotlight needs the shared converter, the rasteriser saves fog
during the depth comparison.

The sunlight term may be negative for opaque pixels with sun clamping
off. Keep its sign through specular addition and fog mixing, including
the 16× translator map. Step 1.0 limits light intensity to one. All
steps limit the upper RGB value to one before fog and clamp to the
full output range after fog. See Supermodel's fragment shader in
`Graphics/New3D/R3DShaderTriangles.h`, `main()`. The `signed_fog`,
`signed_fog15` and `clamped_fog` scenes check these limits on cyan
fog with a fixed shade of −1, including a fog factor above one.

The sampler accepts a request on `req_valid && !busy`. It can accept later samples while earlier ones are in the cache or filter. Each response has one `resp_valid` pulse, in order. The sampler retains tap number, format and blend weights in a 64-entry queue until the matching response arrives. Dilation order and separate rounding of the horizontal, vertical and level blends are preserved.

Mercury samples `block_culling` at frame start. A blocked draw clears the colour surface to opaque white, resets the line-of-sight results and skips geometry. It still produces a completed image. Both the bulk clear and per-pixel paths reset the checkerboard marks. A normal draw clears to transparent before traversal. See `RefRenderer::render_frame` in the local reference and Supermodel's `CNew3D::RenderFrame` in `Src/Graphics/New3D/New3D.cpp` for the colour choice.

Before any triangle draws, the colour clear leaves a uniform background. A fully contained ambient or scroll fog rectangle can blend once and send the blended colour and clipped, half-open bounds to the bulk writer. The resulting rectangle becomes the new known uniform region. A fog pass extending beyond it reads and blends the actual destination pixels. The viewport origin can be above the screen, so the rasterizer clips the signed Y coordinate before forming an address.

Frame completion publishes raw colour plus one checkerboard mark per pixel. The scanner can read the previous frame while rendering proceeds. A depth-only clear preserves colour and marks across viewport priorities. On DE25 the scan slot stays fixed until the next scan starts.

`r3d_resolve` takes marked RGBA in display order, left to right and top to bottom. Start with row zero and feed a dummy sample at the end of each row (x = 496), then a dummy row (y = 384) including its dummy sample. Stalls are allowed between any samples. Row zero primes two M20K line buffers. From row one onward each row produces the resolved row above it. The dummy samples supply no colour. The controller waits for the last output pixel before releasing the corresponding Tilegen row.

All four neighbour channels use one scale selected by the sample count. Three neighbours use the rounded 171/512 factor. One, two and four retain the original shifts with truncation. Copy, mix and over share the same two weighted products and reciprocal stage. The weights sum to 255 for copy and mix, and to the output alpha for over. Copy preserves the centre alpha even when it is zero.

A weighted channel is at most 65,025. On this interval, `(257 * n + 32896) >> 16` is exactly the nearest integer to `n / 255`. Over keeps its rounded Q16 reciprocal and half-unit output bias. At an alpha of zero the reciprocal and weighted sum are both zero. Otherwise the worst possible product including rounding is bounded by `255 * 65536 + 255 * 255 / 2 + 32768`, which fits in 24 bits.

## Step 1.5 hardware switches (`step15`)

Asserting the runtime `step15` input enables Step 1.5 behaviour across the
Real3D pipeline without changing Step 1.0 output:

- **Direct texture upload (`r3d_tex_upload.sv`):** accepts `direct_en` and
  `direct_hdr` for headerless uploads triggered by the 3-word `0x9000_0000`
  port in `m3_r3d_host.sv` (`+0` word offset instead of `+2`; `poly_ram` for
  addresses `< 0x10_0000`, `vrom` for `>= 0x10_0000`).
- **10-word culling nodes & `NodeAttributes` stack (`r3d_geom.sv`):** reads
  extended words `node_ext1`/`node_ext2` (`modelScale`, `disableCulling`,
  `texOffsetX`/`texOffsetY`, `page` XOR), stacks them in a `64×43` `u_nastk`
  aligned with `mat_sp`, applies `inv_model_scale` normal rescaling via
  `FP32_RCP`, and resets attributes per viewport.
- **Fixed-point precision (`r3d_geom.sv`):** switches model vertices from
  `16.8` to `13.11` and `textureNP` from `12.12` to `10.14`.
- **Lighting & luminous shading (`r3d_raster.sv`):** clamps `sunFactor` to
  `[-1.0, +1.0]`, disables `intensityClamp` on Step 1.5 so `lightIntensity`
  can exceed `1.0` before final RGB clamp, enables plane 4 (`shade`) for
  unlit `fixed_shading` polygons, and applies Step 1.5 luminous scaling
  (`*(1.0 + fsFixedShade + ambient)` when `fixed_shading`, else `*1.5`).

## Simulation

Focused Verilator testbenches and the C++ golden reference live in
`cores/fes-model3/sim/real3d`:

```sh
cd cores/fes-model3/sim/real3d
make test
```

Targets:
- `ref`: C++ golden software reference across synthetic Step 1.0 and Step 1.5 scenes (`496×384 @ 57.52 Hz`).
- `lint`: `verilator --lint-only -Wall` across all top modules (0 warnings).
- `test-fp32`: 100k vectors per op (`ADD`/`SUB`/`MUL`/`ITOF` `max_ulp=0`), and back-to-back reciprocal results checked against the scalar unit.
- `test-blk-to-f32` checks continuous conversions, sign, rounding, saturation and underflow against the host integer-to-float conversion.
- `test-tex-upload`: 12 bit-exact upload cases across the full 8 MiB `tex_ram`, including a 128×128 mip chain, a short packet and a headerless transfer. Checks both ports under independent stalls, delayed final writes and reset with a read and write outstanding.
- `test-geom`: synthetic scenes vs golden reference (`ClippedTriRef`), including a strip with shared vertices and changing shading modes and overlapping viewports at the same priority. The traversal tests exercise 63 levels of matrix state, an inverse environment matrix and both orders of completion for detail-table reads and distance calculations. The VROM scenes check a mirrored model, a header and vertex crossing the 32 MiB boundary, and a truncated polygon at the end of the 24-bit address range.
- `test-tex-cache` checks ordered 2×2 responses, every row and column of two resident tiles, two-way replacement and hint order with delays between rows. Cases cover pending hits, a third miss, active-way reuse, release of one reader group while another waits, and cancellation by flush or reset.
- `test-tex-sample`: 4,096 log intervals, 254 powers of two, 132 individual cases and two ordered streams of 1,056 and 960 samples covering all 12 formats, wrapping, mip/micro, 1,024-texel coordinates at all four micro scales, invert, contour, and dilation.
- `test-resolve` checks six 496 × 384 images against a pixel reference, including transparent copies, alternating layers, edges, random stalls and reset with samples in flight. It checks every valid and idle cycle.
- `test-specular-lobe` checks all 65,536 combinations of signed input and shininess against sequential rounded squares and changes the input during a hold after each sample.
- The `specular_gain` scene checks all 512 combinations of gain, smooth or flat shading, and shininess under a quarter-strength sun. It checks the reference at every quad centre and allows at most one channel level of error across the rendered surface.
- `perf_bench` checks depth coverage and colour on 1,000 textured triangles. `viewport_edges` checks the visible corner of an 8,192 by 8,192 viewport and a shared diagonal through 352 sample centres. Both run with and without forced depth stalls.
- `test-tri-queue` compares the complete stream through wrap, delayed write responses, independent stalls, capacity exhaustion and reset during partial writes and refills. `viewport_spill` holds a viewport change behind the spill in the full renderer.
- `test-top` exercises `r3d_top` across the full scene set (`bad_px <= 0.5%`, `los=OK`). The `block_culling` scene checks every pixel and forbids geometry and texture reads. The `sample_grid` scene requires zero pixels outside the per-channel tolerance. The `specular_fpu_race` scene requires `bad_px == 0` for alternating specular triangles under shared-FPU `FP32_RSQRT` contention during `ST_TRI_SETUP`. The `depth_windows` scene checks exact colour and line of sight after an equal-depth repaint, two isolated pixels, a half-covered strip and a second priority. With immediate or delayed depth responses at least half the occluded quad must avoid reads. The `depth_pairs` scene overlaps red and green quads at five sizes and two distinct depths in the same coarse bin. Each of the 1,952 covered pixels must see clear depth once and nonzero depth on the second visit. Only red can be visible, with exact RGBA. The `edge_units` scene requires exact RGBA on three strips whose side edges start at pixel centres and end one subpixel to either side or exactly on the centre. The `span_grid` scene checks exact RGBA values along diagonal strips one, four and sixteen pixels wide, with sample centres on both rising and falling edges. Green changes every two columns to check that U stays aligned when the starting column changes. The `spot_grid` scene checks exact RGBA values across 40 viewports covering centre offsets, radius thresholds and signed extremes. The synthetic `perf_bench` includes a spotlight strictly between samples and must fit in 1,738,400 clocks with immediate memory responses. Set `R3D_STALL_DEPTH=1` for independent depth-read and framebuffer-write delays.

Out-of-context Agilex 5 fit results live in
[`cores/fes-model3/fit/real3d/RESULTS.md`](../../fit/real3d/RESULTS.md).
