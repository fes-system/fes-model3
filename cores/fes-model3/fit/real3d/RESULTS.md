# Out-of-context Quartus Pro 26.3 fit results (`r3d_top`)

Device: `A5EB013BB23BE4SCS` (Agilex 5, 46,800 ALMs, 358 M20K, 188 DSP).
Quartus: `Version 26.3.0 Build 114 10/14/2026 SC Pro Edition`.
Constraint: `create_clock -name clk -period 10.000 [get_ports {clk}]`
(`100.0 MHz`), `derive_clock_uncertainty`, `VIRTUAL_PIN ON` on all non-`clk`
ports.

Gates: **≤ 20,000 ALMs** and **≥ 100.0 MHz** restricted Fmax across all
published corners (`Setup`, `Hold`, and `Minimum Pulse Width` slack ≥ `0.000 ns`).

| Iteration | Head SHA | ALMs (46,800) | % | Regs | M20K (358) | DSP (188) | Restricted Fmax | Setup Slack (ns) | Hold Slack (ns) | MPW Slack (ns) | Status |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| Initial integration | `aa448b2` | 25,373 | 54% | 26,352 | 19 | 69 | 69.44 MHz | -4.401 | +0.038 | — | **FAIL** |
| Shared 2-stage FPU, FF/DSP trim | `68e4424` | 21,553 | 46% | 23,829 | 16 | 37 | 92.84 MHz | -0.771 | +0.012 | +4.459 | **FAIL** |
| Pipelined resolve + FP32 add1, M20K tags, drop dup VP regs | `dab6844` | 19,383 | 41% | 19,561 | 16 | 34 | 110.71 MHz | +0.967 | +0.094 | +4.458 | **PASS** |
| Codex R1 P2 fixes (low-cull pre-scan, LOS clear, ambient fog, seq dilation) | `b8abefb` | **19,650** | **42%** | **19,849** | **16** | **34** | **102.99 MHz** | **+0.290** | **+0.058** | **+4.458** | **PASS** |

## Final (`b8abefb`) multicorner timing summary

- Worst-case Setup (`Slow fix4 0C Model`): **`+0.290 ns`**, TNS `0.000 ns`, `0` failing endpoints (`102.99 MHz` restricted Fmax)
- Worst-case Hold (`Fast fix4 0C Model`): **`+0.058 ns`**, TNS `0.000 ns`, `0` failing endpoints
- Worst-case Minimum Pulse Width (`Slow fix4a 0C Model`): **`+4.458 ns`**, TNS `0.000 ns`, `0` failing endpoints

## Final (`b8abefb`) per-entity breakdown

| Instance | Module | ALMs | Regs | M20K | DSP |
| --- | --- | ---: | ---: | ---: | ---: |
| `u_geom` | `r3d_geom` | 8,924.8 | 12,050 | 6 | 0 |
| `u_rast` | `r3d_raster` | 5,590.5 | 5,209 | 1 | 16 |
| `u_fpu` | `r3d_fp32` | 1,945.0 | 376 | 0 | 2 |
| `u_tsamp` | `r3d_tex_sample` | 1,631.7 | 624 | 0 | 16 |
| `u_tcache` | `r3d_tex_cache` | 365.1 | 424 | 9 | 0 |
| `u_txup` | `r3d_tex_upload` | 356.5 | 377 | 0 | 0 |
| Total (incl. `r3d_top` glue) | `r3d_top` | **19,650** | **19,849** | **16** | **34** |

Headroom: **350 ALMs** under the 20,000-ALM gate and **+2.99 MHz**
(**+0.290 ns** setup slack) above the 100.0 MHz target. Total block memory
bits: `64,100 / 7,331,840 (< 1%)`.
