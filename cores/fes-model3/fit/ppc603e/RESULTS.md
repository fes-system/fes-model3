# Out-of-context Quartus Pro 26.3 fit results (`ppc603e`)

Device: `A5EB013BB23BE4SCS` (Agilex 5, 46,800 ALMs, 358 M20K, 188 DSP).
Quartus: `Version 26.3.0 Build 114 10/14/2026 SC Pro Edition`
(`bin/quartus_sh` sha256 `06c1bd805bc078d9636015c472e09a054160c405f3f06b7c555e7a4b6f7d3f14`,
`linux64/quartus_sh` sha256 `5bafd5c88c17a0ac82d950a23ac688b7ddbea7300676a48c02b9924139e0f636`).

Gates: `u_cpu` ≤ **9,000 ALMs**; all published corners pass at **66.67 MHz** (target **100 MHz**).

| Phase | Head SHA | Clock (MHz) | `u_cpu` ALMs | `u_cpu` Regs | `u_cpu` M20K | `u_cpu` DSP | Top ALMs | Worst Setup (ns) | Worst Hold (ns) | Worst Pulse (ns) | Min Rest. Fmax (MHz) | Status |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| Baseline (int only) | `10f27a1` | 100.0 | **4,322.5** | 4,722 | 2 | 2 | 4,521.0 | +1.448 | +0.002 | +4.468 | 116.93 | **PASS** |
| Phase 2 (FPU, unoptimised) | `d1c41bd` | 100.0 | **10,428.8** | 9,747 | 6 | 3 | 10,626.2 | +1.008 | +0.010 | +4.467 | 111.21 | **PASS timing / FAIL area gate** |
| Phase 2+3a (FPU opt, TGPR) | `f0fb76f` | 100.0 | **9,364.5** | 11,428 | 6 | 3 | 9,562.2 | +0.712 | +0.003 | +4.468 | 107.67 | **PASS timing / FAIL area gate** |

## Phase 2 (FPU, unoptimised) per-entity breakdown

Timing closed cleanly at 100 MHz (`111.21 MHz` min restricted Fmax, 3 DSP, 6 M20K),
but `u_cpu` exceeded the 9,000-ALM budget (`10,428.8` ALMs, +6,106.3 ALMs over baseline):

- `u_fpu`: 4,108.6 ALMs total (`3,859.2` self, `150.4` `u_mul`, `88.0` `u_div`, `11.0` `u_rsqrte`) — duplicated 112-bit/52-bit shifters, dual subtractors, and 8 `apply_fpscr`/FPRF instantiations.
- `u_fpr`: 1,036.7 ALMs, 2,198 regs — `bank_a` and `bank_b` inferred 2 M20Ks each, while `bank_c` fell back to FFs (combinational read + bypass).
- `u_lsu`: 1,187.5 ALMs (up from 568.2 ALMs) — per-size byte-assembly loops for FP 8-byte splits.
- `u_cpu` self: 1,910.2 ALMs (up from 1,562.5 ALMs) — includes 192 bits of `id_ex_fr*_val` registers.

## Phase 2+3a (FPU opt, TGPR) per-entity breakdown

Moving `u_fpr` to 3 registered-read M20K `ppc603e_sdpram` banks and sharing the FPU's
112-bit shifter, 113-bit adder, and `apply_fpscr`/FPRF classifier cut FPU+FPR by over
2,300 ALMs while closing 100 MHz (`107.67 MHz` min restricted Fmax, 3 DSP, 6 M20K):

- `u_fpr`: **0.0 ALMs** (down from 1,036.7 ALMs; all 3 banks in M20K, 6 M20K total).
- `u_fpu`: **3,049.1 ALMs** total (**2,809.5** self, down from 3,859.2 self; `u_mul` 141.1, `u_div` 88.4, `u_rsqrte` 10.0).
- `u_cpu` self: **1,671.0 ALMs** (down from 1,910.2 ALMs).
- `u_lsu`: **1,210.2 ALMs** (awaiting shared 64-bit byte-rotator rewrite).
- `u_rf`: **1,775.0 ALMs** (up from 569.7 ALMs, **0 M20K**, 3,510 regs) — widening GPR to 64 entries for TGPR caused all 3 banks to fall back to FFs. Fixing `u_rf` to explicit `ppc603e_sdpram #(32, 64)` recovers ~1,700 ALMs.

## Baseline vs Yosys estimate

The pre-Quartus Yosys Cyclone V estimate (`synth_intel_alm -family cyclonev -top ppc603e`)
predicted roughly **3,500–4,500 ALMs**, 3,472 FFs, 2 M10K, and 2 MUL18×18 + 2 MUL27×27.
On Agilex 5 under Quartus Pro 26.3, `u_cpu` landed at **4,322.5 ALMs** (inside the
predicted range and well under the 5,500-ALM integer budget), 4,722 registers (including
replicated/retimed logic), 2 M20Ks (2,048 bits), and 2 DSP blocks, closing **100 MHz**
across all four published corners (`Slow fix4 100C`, `Slow fix4 0C`, `Slow fix4a 0C`,
`Fast fix4 0C`) with **+1.448 ns** setup slack (**116.93 MHz** min restricted Fmax).
