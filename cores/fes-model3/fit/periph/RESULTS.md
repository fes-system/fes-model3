# Out-of-context Quartus Pro 26.3 fit results (`m3_periph_top`)

Device: `A5EB013BB23BE4SCS` (Agilex 5, 46,800 ALMs, 358 M20K, 188 DSP).
Quartus: `Version 26.3.0 Build 114 10/14/2026 SC Pro Edition`.
Constraint: `create_clock -name clk -period 10.000 [get_ports {clk}]`
(`100.0 MHz`), `derive_clock_uncertainty`, `VIRTUAL_PIN ON` on all non-`clk`
ports.

| Run | Head SHA | ALMs (46,800) | % | Regs | M20K (358) | DSP (188) | Restricted Fmax | Setup (ns) | Hold (ns) | MPW (ns) | Status |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| M3a initial | `96451cf` | **3,329** | **7%** | **3,536** | **4** | **3** | **126.31 MHz** | **+2.083** | **+0.095** | **+4.460** | **PASS** |

*(The 3 DSP blocks are inferred in `u_tilegen`'s 2D/3D straight-alpha compositor
blend; `0` DSPs elsewhere.)*

## Per-entity breakdown (`96451cf`)

| Instance | Module | ALMs | Regs | M20K | DSP |
| --- | --- | ---: | ---: | ---: | ---: |
| `u_tilegen` | `m3_tilegen` | 953.8 | 1,484 | 2 | 3 |
| `u_scsi` | `m3_53c810` | 889.6 | 657 | 0 | 0 |
| `u_io` | `m3_io_5649` | 286.0 | 187 | 1 | 0 |
| `u_mpc105` | `m3_mpc105` | 255.0 | 316 | 1 | 0 |
| `u_jtag` | `m3_jtag` | 243.1 | 608 | 0 | 0 |
| `u_usart` | `m3_usart_8251` | 115.9 | 174 | 0 | 0 |
| `u_rtc` | `m3_rtc_72421` | 104.2 | 86 | 0 | 0 |
| `u_sys` | `m3_sys_regs` | 28.1 | 24 | 0 | 0 |
| Total (`m3_periph_top`) | `m3_periph_top` | **3,329** | **3,536** | **4** | **3** |

## Cumulative Step 1.0 budget (M1 + M2 + M3a)

| Subsystem | ALMs (46,800) | M20K (358) | DSP (188) | Min Fmax |
| --- | ---: | ---: | ---: | ---: |
| `ppc603e` (M1) | 8,617 | 43 | 3 | 113.07 MHz |
| `r3d_top` (M2) | 19,650 | 16 | 34 | 102.99 MHz |
| `m3_periph_top` (M3a) | 3,329 | 4 | 3 | 126.31 MHz |
| **Combined** | **31,596 (67.5%)** | **63 (17.6%)** | **40 (21.3%)** | **102.99 MHz** |

Remaining headroom for M3b bus/arbiters, M4 DE25 shell, and M5 `fx68k` + dual
SCSP: **15,204 ALMs**, **295 M20K**, **148 DSP**.
