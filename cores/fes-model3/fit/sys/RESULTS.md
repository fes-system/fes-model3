# Out-of-context Quartus Pro 26.3 fit results (`model3_sys`)

Device: `A5EB013BB23BE4SCS` (Agilex 5, 46,800 ALMs, 358 M20K, 188 DSP).
Quartus: `Version 26.3.0 Build 114 10/14/2026 SC Pro Edition`.
Constraint: `create_clock -name clk -period 10.000 [get_ports {clk}]`
(`100.0 MHz`), `derive_clock_uncertainty`, `VIRTUAL_PIN ON` on all non-`clk`
ports. Optimization mode: `HIGH PERFORMANCE EFFORT`.

| Run | Head SHA | ALMs (46,800) | % | Regs | M20K (358) | DSP (188) | Restricted Fmax | Setup (ns) | Hold (ns) | MPW (ns) | Status |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| M3b initial | `d84bb0e` | 32,937 | 70% | 32,686 | 64 | 40 | 113.08 MHz | +1.157 | +0.053 | +4.457 | PASS |
| M3b Codex R1 fixes | `a0135ec` | **32,814** | **70%** | **32,535** | **64** | **40** | **110.66 MHz** | **+0.963** | **+0.077** | **+4.459** | **PASS** |

- Block memory bits: `399,076 / 7,331,840 (5%)`
- Virtual-pin ALMs counted inside total: `695 / 46,800 (1%)`
- Worst-case corner: `Slow fix4 0C Model` (Setup/MPW), `Fast fix4 0C Model` (Hold)
- `TNS = 0.000` across Setup, Hold, and Minimum Pulse Width (`0` failing endpoints)

## Top-level subsystem breakdown (`a0135ec`)

| Instance | Module | ALMs | Regs | M20K | DSP |
| --- | --- | ---: | ---: | ---: | ---: |
| `u_r3d` | `r3d_top` | 19,313.3 | 20,127 | 16 | 34 |
| `u_cpu` | `ppc603e` | 8,916.6 | 7,224 | 43 | 3 |
| `u_periph` | `m3_periph_top` | 2,649.4 | 3,612 | 4 | 3 |
| `u_bus` | `m3_bus` | 858.2 | 926 | 0 | 0 |
| `u_r3d_host` | `m3_r3d_host` | 175.3 | 278 | 1 | 0 |
| Top glue / arbiters / scanout | `model3_sys` | 903.7 | 368 | 0 | 0 |
| **Total (`model3_sys`)** | `model3_sys` | **32,814** | **32,535** | **64** | **40** |

## Remaining Agilex 5 headroom

| Resource | Used (`model3_sys`) | Available | Remaining for M4 shell + M5 sound |
| --- | ---: | ---: | ---: |
| ALMs | 32,814 (70.1%) | 46,800 | **13,986 ALMs (29.9%)** |
| M20K | 64 (17.9%) | 358 | **294 M20K (82.1%)** |
| DSP | 40 (21.3%) | 188 | **148 DSP (78.7%)** |
