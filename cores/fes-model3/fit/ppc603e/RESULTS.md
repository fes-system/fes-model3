# Out-of-context Quartus Pro 26.3 fit results (`ppc603e`)

Device: `A5EB013BB23BE4SCS` (Agilex 5, 46,800 ALMs, 358 M20K, 188 DSP).
Quartus: `Version 26.3.0 Build 114 10/14/2026 SC Pro Edition`
(`bin/quartus_sh` sha256 `06c1bd805bc078d9636015c472e09a054160c405f3f06b7c555e7a4b6f7d3f14`,
`linux64/quartus_sh` sha256 `5bafd5c88c17a0ac82d950a23ac688b7ddbea7300676a48c02b9924139e0f636`).

Gates: `u_cpu` ≤ **9,000 ALMs**; all published corners pass at **66.67 MHz** (target **100 MHz**).

| Phase | Head SHA | Clock (MHz) | `u_cpu` ALMs | `u_cpu` Regs | `u_cpu` M20K | `u_cpu` DSP | Top ALMs | Worst Setup (ns) | Worst Hold (ns) | Worst Pulse (ns) | Min Rest. Fmax (MHz) | Status |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| Baseline (int only) | `10f27a1` | 100.0 | **4,322.5** | 4,722 | 2 | 2 | 4,521.0 | +1.448 | +0.002 | +4.468 | 116.93 | **PASS** |

## Baseline vs Yosys estimate

The pre-Quartus Yosys Cyclone V estimate (`synth_intel_alm -family cyclonev -top ppc603e`)
predicted roughly **3,500–4,500 ALMs**, 3,472 FFs, 2 M10K, and 2 MUL18×18 + 2 MUL27×27.
On Agilex 5 under Quartus Pro 26.3, `u_cpu` landed at **4,322.5 ALMs** (inside the
predicted range and well under the 5,500-ALM integer budget), 4,722 registers (including
replicated/retimed logic), 2 M20Ks (2,048 bits), and 2 DSP blocks, closing **100 MHz**
across all four published corners (`Slow fix4 100C`, `Slow fix4 0C`, `Slow fix4a 0C`,
`Fast fix4 0C`) with **+1.448 ns** setup slack (**116.93 MHz** min restricted Fmax).
