# Out-of-context Quartus Pro 26.3 fit results (`m3_periph_top`)

Device: `A5EB013BB23BE4SCS` (Agilex 5, 46,800 ALMs, 358 M20K, 188 DSP).
Quartus: `Version 26.3.0 Build 114 10/14/2026 SC Pro Edition`.
Constraint: `create_clock -name clk -period 10.000 [get_ports {clk}]`
(`100.0 MHz`), `derive_clock_uncertainty`, `VIRTUAL_PIN ON` on all non-`clk`
ports.

| Run | Head SHA | ALMs (46,800) | % | Regs | M20K (358) | DSP (188) | Restricted Fmax | Setup (ns) | Hold (ns) | MPW (ns) | Status |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| M3a initial | `96451cf` | 3,329 | 7% | 3,536 | 4 | 3 | 126.31 MHz | +2.083 | +0.095 | +4.460 | PASS |
| M3a Codex R1 fixes | `d56099e` | **3,455** | **7%** | **3,532** | **4** | **3** | **125.61 MHz** | **+2.039** | **+0.095** | **+4.460** | **PASS** |

*(The 3 DSP blocks are inferred in `u_tilegen`'s 2D/3D straight-alpha compositor
blend; `0` DSPs elsewhere.)*

## Per-entity breakdown (`d56099e`)

| Instance | Module | ALMs | Regs | M20K | DSP |
| --- | --- | ---: | ---: | ---: | ---: |
| `u_tilegen` | `m3_tilegen` | 980.8 | 1,481 | 2 | 3 |
| `u_scsi` | `m3_53c810` | 977.9 | 656 | 0 | 0 |
| `u_io` | `m3_io_5649` | 291.5 | 184 | 1 | 0 |
| `u_mpc105` | `m3_mpc105` | 257.0 | 315 | 1 | 0 |
| `u_jtag` | `m3_jtag` | 242.7 | 614 | 0 | 0 |
| `u_usart` | `m3_usart_8251` | 117.6 | 176 | 0 | 0 |
| `u_rtc` | `m3_rtc_72421` | 104.7 | 81 | 0 | 0 |
| `u_sys` | `m3_sys_regs` | 28.7 | 25 | 0 | 0 |
| Total (`m3_periph_top`) | `m3_periph_top` | **3,455** | **3,532** | **4** | **3** |

## Cumulative Step 1.0 budget (M1 + M2 + M3a)

| Subsystem | ALMs (46,800) | M20K (358) | DSP (188) | Min Fmax |
| --- | ---: | ---: | ---: | ---: |
| `ppc603e` (M1) | 8,617 | 43 | 3 | 113.07 MHz |
| `r3d_top` (M2) | 19,650 | 16 | 34 | 102.99 MHz |
| `m3_periph_top` (M3a) | 3,455 | 4 | 3 | 125.61 MHz |
| **Combined** | **31,722 (67.8%)** | **63 (17.6%)** | **40 (21.3%)** | **102.99 MHz** |

Remaining headroom for M3b bus/arbiters, M4 DE25 shell, and M5 `fx68k` + dual
SCSP: **15,078 ALMs**, **295 M20K**, **148 DSP**.
