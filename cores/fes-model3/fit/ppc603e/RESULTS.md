# Out-of-context Quartus Pro 26.3 fit results (`ppc603e`)

Device: `A5EB013BB23BE4SCS` (Agilex 5, 46,800 ALMs, 358 M20K, 188 DSP).
Quartus: `Version 26.3.0 Build 114 10/14/2026 SC Pro Edition`
(`bin/quartus_sh` sha256 `06c1bd805bc078d9636015c472e09a054160c405f3f06b7c555e7a4b6f7d3f14`,
`linux64/quartus_sh` sha256 `5bafd5c88c17a0ac82d950a23ac688b7ddbea7300676a48c02b9924139e0f636`).

Gates: Phase 1–4 `u_cpu` ≤ **9,000 ALMs** at **66.67 MHz** (target **100 MHz**);
Step 1.5 synchronous `3:2` `ppc_clk : machine_clk` target is **150.0 MHz**
across all four published Agilex 5 corners.

| Phase | Head SHA | Clock (MHz) | `u_cpu` ALMs | `u_cpu` Regs | `u_cpu` M20K | `u_cpu` DSP | Top ALMs | Worst Setup (ns) | Worst Hold (ns) | Worst Pulse (ns) | Min Rest. Fmax (MHz) | Status |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| Baseline (int only) | `10f27a1` | 100.0 | **4,322.5** | 4,722 | 2 | 2 | 4,521.0 | +1.448 | +0.002 | +4.468 | 116.93 | **PASS** |
| Phase 2 (FPU, unoptimised) | `d1c41bd` | 100.0 | **10,428.8** | 9,747 | 6 | 3 | 10,626.2 | +1.008 | +0.010 | +4.467 | 111.21 | **PASS timing / FAIL area gate** |
| Phase 2+3a (FPU opt, TGPR) | `f0fb76f` | 100.0 | **9,364.5** | 11,428 | 6 | 3 | 9,562.2 | +0.712 | +0.003 | +4.468 | 107.67 | **PASS timing / FAIL area gate** |
| Phase 3 (MMU + GPR BRAM) | `1523313` | 100.0 | **8,801.9** | 9,945 | 17 | 3 | 9,006.6 | +0.232 | +0.000 | +4.467 | 102.38 | **PASS timing / FAIL area gate** |
| Phase 3 (MMU + FPU/LSU/pipe opt) | `bc4073f` | 100.0 | **7,967.4** | 6,986 | 17 | 3 | 8,169.8 | +1.157 | +0.005 | +4.468 | 113.08 | **PASS** |
| Phase 4 (caches, FF valid/dirty) | `ef0e8ab` | 100.0 | **12,555.8** | 9,129 | 43 | 3 | 12,771.2 | +0.745 | +0.000 | +4.467 | 108.05 | **PASS timing / FAIL area gate** |
| Phase 4 (caches, M20K meta) | `70b4a07` | 100.0 | **8,592.5** | 7,158 | 43 | 3 | 8,806.7 | +0.889 | +0.005 | +4.468 | 109.76 | **PASS** |
| Phase 4 (Codex R1 P2 fixes) | `856f39f` | 100.0 | **8,616.1** | 7,159 | 43 | 3 | 8,833.4 | +0.700 | +0.004 | +4.468 | 107.53 | **PASS** |
| Phase 4 (Codex R2 P2 fix — final) | `4b6ec11` | 100.0 | **8,617.0** | 7,162 | 43 | 3 | 8,833.9 | +1.156 | +0.009 | +4.468 | 113.07 | **PASS** |
| Step 1.5 PVR + 150 MHz Fmax (pass 10) | `fc8402e` | 150.0 | **9,704.6** | 15,273 | 45 | 6 | 9,919.0 | +0.002 | +0.000 | +2.700 | 150.04 | **PASS** |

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

## Phase 3 (MMU + GPR BRAM) per-entity breakdown

Moving `u_rf` to 3 registered-read M20K `ppc603e_sdpram #(32, 64)` banks cut `u_rf` by
1,737 ALMs while closing 100 MHz (`102.38 MHz` min restricted Fmax, 17 M20K, 3 DSP),
but `u_cpu` landed at **8,801.9 ALMs** (over the 8,300-ALM Phase 3 checkpoint gate):

- `u_rf`: **37.6 ALMs** (down from 1,775.0 ALMs; 3 M20K, 109 regs).
- `u_fpr`: **0.0 ALMs** (6 M20K, 79 regs).
- `u_dtlb` + `u_itlb` + `u_ibat`: **113.4 + 145.7 + 65.1 = 324.2 ALMs** (8 M20K).
- `u_fpu`: **3,138.7 ALMs** (`2,893.2` self, 5,105 ALUTs, 3,050 regs; `u_mul` 147.0, `u_div` 88.5, `u_rsqrte` 10.0).
- `u_cpu` self: **2,181.4 ALMs** (3,184 ALUTs, 2,860 regs — up from 1,671.0 ALMs).
- `u_lsu`: **1,328.2 ALMs** (`1,294.4` self, 2,224 ALUTs, 869 regs — 5 separate 64-bit shifters).
- `u_spr`: **757.6 ALMs** (680 ALUTs, 2,304 regs).
- `u_rot` 386.8, `u_alu` 243.5, `u_muldiv` 209.1, `u_decode` 189.7, `u_except` 5.2 ALMs.

## Phase 3 (MMU + FPU/LSU/pipe opt) per-entity breakdown

Folding `u_fpu` onto two 112-bit accumulators with a multi-cycle `{16, 4, 1}` shifter
(dropping `lzc52`/`lzc112`/`tzc112`/`bitrev112`), collapsing `u_lsu` `ST_REQ` to one
64-bit byte rotator, reusing `pipe_wb_t.rd_val`, and narrowing `*_fault_srr1` to 2-bit
codes cut **834.5 ALMs** and **2,959 registers** while raising Fmax to **113.08 MHz**
(`+1.157 ns` setup, `17` M20K, `3` DSP; **1,032.6 ALMs** headroom under the 9,000-ALM final gate):

- `u_fpu`: **2,179.8 ALMs** (down −958.9 from 3,138.7; self 1,904.6, 3,225 ALUTs, 1,068 regs; `u_mul` 174.1, `u_div` 91.1, `u_rsqrte` 10.0).
- `u_cpu` self: **2,281.9 ALMs** (3,336 ALUTs, 1,744 regs — down −1,116 regs from 2,860).
- `u_lsu`: **1,369.8 ALMs** (1,336.0 self, 2,205 ALUTs, 652 regs; `u_dbat` 33.9).
- `u_spr`: **728.4 ALMs** (675 ALUTs, 2,140 regs).
- `u_rot` 405.1, `u_alu` 272.3, `u_muldiv` 204.5, `u_decode` 177.9, `u_itlb` 135.9 (4 M20K), `u_dtlb` 104.1 (4 M20K), `u_ibat` 65.5, `u_rf` 38.0 (3 M20K), `u_fpr` 0.0 (6 M20K), `u_except` 4.2 ALMs.

## Phase 4 (caches, FF valid/dirty) diagnostic note

All 26 cache tag/data/PLRU RAMs inferred cleanly into M20K (`0.0 ALMs` each) and
100 MHz timing closed (`108.05 MHz`, `+0.745 ns` setup, `43` M20K, `3` DSP), but the
128×4 FF `valid`/`dirty` arrays caused Quartus Pro to duplicate write-enable decoders:
`u_dcache` hit **3,650.4 ALMs** (7,124 synth ALUTs, 1,610 regs) and `u_icache` hit
**793.6 ALMs** (1,120 synth ALUTs, 741 regs). Moving `{valid, dirty, plru}` into a
single M20K `u_meta` RAM per cache with a 128-cycle background clear loop removes those
decoders completely.

## Phase 4 (caches, M20K meta) per-entity breakdown

Packing `{valid, (dirty), plru}` into a single M20K `u_meta` RAM per cache
(`128×7` I-cache, `128×11` D-cache) with a 128-cycle background clear loop on
reset/`ICFI`/`DCFI` eliminated the FF write-enable decoders, cutting **3,963.3 ALMs**
and **1,971 registers** while raising Fmax to **109.76 MHz** (`+0.889 ns` setup,
`+0.005 ns` hold, `+4.468 ns` min pulse, `43/358` M20K = `304,832` bits, `3/188` DSP;
**407.5 ALMs** headroom under the 9,000-ALM final gate):

| Corner | Fmax (MHz) | Restricted Fmax (MHz) | Setup (ns) | Hold (ns) | Min Pulse (ns) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Slow fix4 100C Model | 123.15 | 123.15 | +1.880 | +0.005 | +4.479 |
| Slow fix4 0C Model | 109.81 | 109.81 | +0.893 | +0.106 | +4.468 |
| Slow fix4a 0C Model | 109.76 | 109.76 | +0.889 | +0.047 | +4.469 |
| Fast fix4 0C Model | 196.70 | 196.70 | +4.916 | +0.005 | +4.597 |

Note: `u_cpu` registers are reported as `7,158` in `fit-result.json` (total including
packed/replicated registers across the hierarchy; Fitter's entity table reports `5,952`
dedicated logic registers in `u_cpu` and `6,256` at top).

- `u_cpu` self: **2,249.2 ALMs** (`3,296` ALUTs, `1,388` dedicated regs).
- `u_fpu`: **2,166.6 ALMs** (`1,900.1` self, `3,609` ALUTs, `1,405` dedicated regs; `u_mul` `165.2`, `u_div` `91.3`, `u_rsqrte` `10.0`, `1` DSP).
- `u_lsu`: **1,427.2 ALMs** (`1,393.0` self, `2,281` ALUTs, `544` dedicated regs; `u_dbat` `34.2`).
- `u_spr`: **743.5 ALMs** (`671` ALUTs, `1,849` dedicated regs).
- `u_dcache`: **404.3 ALMs** (down −3,246.1 from `3,650.4`; `643` ALUTs, `225` dedicated regs, `13` M20K).
- `u_rot`: **400.3 ALMs** (`669` ALUTs).
- `u_alu`: **260.4 ALMs** (`442` ALUTs).
- `u_muldiv`: **213.5 ALMs** (`439` ALUTs, `178` dedicated regs, `2` DSP).
- `u_decode`: **186.7 ALMs** (`364` ALUTs).
- `u_itlb`: **178.2 ALMs** (`229` ALUTs, `104` dedicated regs, `4` M20K).
- `u_icache`: **148.2 ALMs** (down −645.4 from `793.6`; `274` ALUTs, `88` dedicated regs, `13` M20K).
- `u_dtlb`: **112.9 ALMs** (`205` ALUTs, `104` dedicated regs, `4` M20K).
- `u_ibat`: **61.6 ALMs** (`104` ALUTs).
- `u_rf`: **35.5 ALMs** (`47` ALUTs, `67` dedicated regs, `3` M20K).
- `u_except`: **4.3 ALMs** (`7` ALUTs).
- `u_fpr`: **0.0 ALMs** (`6` M20K).

## Phase 4 (Codex R1 P2 fixes) per-entity breakdown

Two review fixes (preserving `cur_neg_all` on exact cancellation in `fnm*`, and
tracking translated physical word addresses in `lwarx`/`stwcx.` reservations on
both DBAT and DTLB paths) changed `u_cpu` by `+23.6 ALMs` and `1` register
while keeping all four corners cleanly above 100 MHz (`107.53 MHz` min
restricted Fmax, `+0.700 ns` setup, `+0.004 ns` hold, `+4.468 ns` min pulse,
`43/358` M20K = `304,832` bits, `3/188` DSP; **383.9 ALMs** headroom under the
9,000-ALM gate):

| Corner | Fmax (MHz) | Restricted Fmax (MHz) | Setup (ns) | Hold (ns) | Min Pulse (ns) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Slow fix4 100C Model | 120.12 | 120.12 | +1.675 | +0.004 | +4.479 |
| Slow fix4 0C Model | 107.76 | 107.76 | +0.720 | +0.120 | +4.468 |
| Slow fix4a 0C Model | 107.53 | 107.53 | +0.700 | +0.047 | +4.469 |
| Fast fix4 0C Model | 191.61 | 191.61 | +4.781 | +0.004 | +4.597 |

Note: `u_cpu` registers are reported as `7,159` in `fit-result.json` (`5,952`
dedicated logic registers in `u_cpu` and `6,256` at top).

- `u_cpu` self: **2,259.9 ALMs** (`3,299` ALUTs, `1,389` dedicated regs).
- `u_fpu`: **2,179.6 ALMs** (`1,922.2` self, `3,611` ALUTs, `1,405` dedicated regs; `u_mul` `159.6`, `u_div` `87.7`, `u_rsqrte` `10.0`, `1` DSP).
- `u_lsu`: **1,421.7 ALMs** (`1,363.3` self, `2,232` ALUTs, `544` dedicated regs; `u_dbat` `58.4`).
- `u_spr`: **737.1 ALMs** (`670` ALUTs, `1,849` dedicated regs).
- `u_rot`: **406.1 ALMs** (`689` ALUTs).
- `u_dcache`: **405.2 ALMs** (`641` ALUTs, `225` dedicated regs, `13` M20K).
- `u_alu`: **267.5 ALMs** (`442` ALUTs).
- `u_muldiv`: **216.4 ALMs** (`439` ALUTs, `178` dedicated regs, `2` DSP).
- `u_decode`: **185.0 ALMs** (`365` ALUTs).
- `u_itlb`: **173.7 ALMs** (`229` ALUTs, `104` dedicated regs, `4` M20K).
- `u_icache`: **151.8 ALMs** (`274` ALUTs, `87` dedicated regs, `13` M20K).
- `u_dtlb`: **110.5 ALMs** (`205` ALUTs, `104` dedicated regs, `4` M20K).
- `u_ibat`: **60.5 ALMs** (`104` ALUTs).
- `u_rf`: **36.2 ALMs** (`47` ALUTs, `67` dedicated regs, `3` M20K).
- `u_except`: **4.7 ALMs** (`7` ALUTs).
- `u_fpr`: **0.0 ALMs** (`6` M20K).

## Phase 4 (Codex R2 P2 fix — final) per-entity breakdown

Waiting for any pending `wr_msr` before translating instruction fetches (covers
`IR` 1→0 and `PR` transitions cleanly) changed `u_cpu` by `+0.9 ALMs` and `3`
registers while lifting min restricted Fmax to **113.07 MHz** (`+1.156 ns`
setup, `+0.009 ns` hold, `+4.468 ns` min pulse, `43/358` M20K = `304,832` bits,
`3/188` DSP; **383.0 ALMs** headroom under the 9,000-ALM gate):

| Corner | Fmax (MHz) | Restricted Fmax (MHz) | Setup (ns) | Hold (ns) | Min Pulse (ns) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Slow fix4 100C Model | 126.37 | 126.37 | +2.087 | +0.015 | +4.479 |
| Slow fix4 0C Model | 113.37 | 113.37 | +1.179 | +0.140 | +4.468 |
| Slow fix4a 0C Model | 113.07 | 113.07 | +1.156 | +0.067 | +4.469 |
| Fast fix4 0C Model | 202.88 | 202.88 | +5.071 | +0.009 | +4.597 |

Note: `u_cpu` registers are reported as `7,162` in `fit-result.json` (`5,952`
dedicated logic registers in `u_cpu` and `6,256` at top).

- `u_cpu` self: **2,251.4 ALMs** (`3,291` ALUTs, `1,389` dedicated regs).
- `u_fpu`: **2,172.6 ALMs** (`1,912.4` self, `3,611` ALUTs, `1,405` dedicated regs; `u_mul` `158.4`, `u_div` `91.8`, `u_rsqrte` `10.0`, `1` DSP).
- `u_lsu`: **1,429.0 ALMs** (`1,370.3` self, `2,232` ALUTs, `544` dedicated regs; `u_dbat` `58.7`).
- `u_spr`: **734.8 ALMs** (`670` ALUTs, `1,849` dedicated regs).
- `u_rot`: **405.6 ALMs** (`689` ALUTs).
- `u_dcache`: **402.8 ALMs** (`641` ALUTs, `225` dedicated regs, `13` M20K).
- `u_alu`: **264.9 ALMs** (`442` ALUTs).
- `u_muldiv`: **223.4 ALMs** (`439` ALUTs, `178` dedicated regs, `2` DSP).
- `u_decode`: **193.4 ALMs** (`365` ALUTs).
- `u_itlb`: **174.8 ALMs** (`229` ALUTs, `104` dedicated regs, `4` M20K).
- `u_icache`: **148.2 ALMs** (`274` ALUTs, `87` dedicated regs, `13` M20K).
- `u_dtlb`: **110.8 ALMs** (`205` ALUTs, `104` dedicated regs, `4` M20K).
- `u_ibat`: **61.6 ALMs** (`104` ALUTs).
- `u_rf`: **38.9 ALMs** (`47` ALUTs, `67` dedicated regs, `3` M20K).
- `u_except`: **4.7 ALMs** (`7` ALUTs).
- `u_fpr`: **0.0 ALMs** (`6` M20K).

## Step 1.5 PVR + 150.0 MHz Fmax closure (`fc8402e`, pass 10)

Added runtime `step15` `PVR` selection (`32'h0006_0103` when `step15=1`,
`32'h0007_1202` when `step15=0`) and pipelined critical paths across the
integer pipeline, FPU, LSU, caches, and SPR segment register bank to close
**150.0 MHz** across all four Agilex 5 corners (`+46.73 MHz` / `+45.2%` over
the `103.31 MHz` pre-pass baseline at `7bd99317`, `9,603.9` ALMs, `45` M20K,
`6` DSP). Clean out-of-context fit (`dirty: false`, `diagnostic: false`,
`clock_coverage_ok: true`) on `powerboat` against full commit
`fc8402eb74dc8569ca3bdb614fc347f3acde5cef` (`9,704.6` `u_cpu` ALMs,
`14,987` ALUTs, `15,273` dedicated regs, `45/358` M20K = `345,792` bits,
`6/188` DSP; top `9,919` ALMs, `15,608` regs):

| Corner | Fmax (MHz) | Restricted Fmax (MHz) | Setup (ns) | Hold (ns) | Min Pulse (ns) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Slow fix4 100C Model | 168.72 | 168.72 | +0.740 | +0.002 | +2.724 |
| Slow fix4 0C Model | 150.13 | 150.13 | +0.006 | +0.059 | +2.700 |
| Slow fix4a 0C Model | 150.04 | 150.04 | +0.002 | +0.012 | +2.700 |
| Fast fix4 0C Model | 261.57 | 261.57 | +2.844 | +0.000 | +2.933 |

Per-entity breakdown (`ooc-pass10-150m/reports/fes_ppc603e_ooc.fit.rpt`):

- `u_fpu`: **2,607.0 ALMs** (`2,415.2` self, `4,470` ALUTs, `3,245` regs; `u_div` `139.7`, `u_mul` `41.2`, `u_rsqrte` `11.0`, `4` DSP).
- `u_cpu` self: **2,367.0 ALMs** (`3,707` ALUTs, `4,658` regs).
- `u_lsu`: **1,381.3 ALMs** (`1,341.9` self, `2,197` ALUTs, `2,753` regs; `u_dbat` `39.5`).
- `u_spr`: **844.2 ALMs** (`780.4` self, `842` ALUTs, `2,293` regs; 3-port segment MLABs `43.8`, `readback_rtl_0` `20.0`).
- `u_dcache`: **690.0 ALMs** (`857` ALUTs, `712` regs, `13` M20K).
- `u_icache`: **493.2 ALMs** (`491.7` self, `744` ALUTs, `284` regs, `15` M20K).
- `u_alu`: **272.2 ALMs** (`416` ALUTs, `51` regs).
- `u_decode`: **233.0 ALMs** (`404` ALUTs, `44` regs).
- `u_muldiv`: **218.9 ALMs** (`441` ALUTs, `355` regs, `2` DSP).
- `u_rot`: **192.5 ALMs** (`282` ALUTs, `31` regs).
- `u_itlb`: **145.4 ALMs** (`241` ALUTs, `290` regs, `4` M20K).
- `u_dtlb`: **111.7 ALMs** (`173` ALUTs, `270` regs, `4` M20K).
- `u_ibat`: **60.1 ALMs** (`84` ALUTs, `15` regs).
- `u_rf`: **36.8 ALMs** (`46` ALUTs, `145` regs, `3` M20K).
- `u_fpr`: **35.0 ALMs** (`48` ALUTs, `92` regs, `6` M20K).
- `u_except`: **16.4 ALMs** (`35` ALUTs, `35` regs).

## Baseline vs Yosys estimate

The pre-Quartus Yosys Cyclone V estimate (`synth_intel_alm -family cyclonev -top ppc603e`)
predicted roughly **3,500–4,500 ALMs**, 3,472 FFs, 2 M10K, and 2 MUL18×18 + 2 MUL27×27.
On Agilex 5 under Quartus Pro 26.3, `u_cpu` landed at **4,322.5 ALMs** (inside the
predicted range and well under the 5,500-ALM integer budget), 4,722 registers (including
replicated/retimed logic), 2 M20Ks (2,048 bits), and 2 DSP blocks, closing **100 MHz**
across all four published corners (`Slow fix4 100C`, `Slow fix4 0C`, `Slow fix4a 0C`,
`Fast fix4 0C`) with **+1.448 ns** setup slack (**116.93 MHz** min restricted Fmax).
