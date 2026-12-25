# DE25-Nano Full-Chip Fit Results (`de25nano_model3`)

- **Commit:** `cd1c062` (`de25/step1-de25-shell`)
- **Toolchain:** Quartus Prime `26.3.0 Build 114 10/14/2026 SC Pro Edition`
- **Device:** Agilex 5 `A5EB013BB23BE4SCS`
- **Mode:** Full-chip compilation (`OPTIMIZATION_MODE = HIGH PERFORMANCE EFFORT`, real `emif_lpddr4b`, `axil_driver_calibration`, `EMIF_Qsys_iopll_0` 50→100 MHz, `agilex_reset_release`, `altera_jtag_avalon_master`; `FVC1` capture master & beacon on virtual pins for M4b managed Option 2 shell hookup)
- **SOF SHA-256:** `97f6a5ce30b095c0470ac0da77ab90cc7fa41c4c3560a5411bc98886a6690520` (`de25nano_model3.sof`)
- **Compile time / Peak RSS:** `16m16s` / `7.92 GiB`

## Device Utilization

| Resource | Used | Available | Utilization | Remaining |
| --- | ---: | ---: | ---: | ---: |
| **ALMs** | `36,098` | `46,800` | `77 %` | **`10,702`** |
| **Dedicated registers** | `37,520` | — | — | — |
| **RAM blocks (M20K)** | `75` | `358` | `21 %` | **`283`** |
| **Block memory bits** | `432,452` | `7,331,840` | `6 %` | `6,899,388` |
| **DSP blocks** | `41` | `188` | `22 %` | **`147`** |
| **Pins** | `81` | `351` | `23 %` | `270` |
| **PLLs** | `2` | `11` | `18 %` | `9` |

## Hierarchy Breakdown (`fit.place.rpt`)

| Instance | Module | ALMs | Regs | M20K | DSP |
| --- | --- | ---: | ---: | ---: | ---: |
| `u_model3` | `m3_de25_system` | `35,138.7` | `30,677` | `67.0` | `41` |
| ↳ `u_sys` | `model3_sys` | `33,026.0` | `27,957` | `64.0` | `40` |
| &nbsp;&nbsp;↳ `u_r3d` | `r3d_top` | `19,836.7` | `17,466` | `16.0` | `34` |
| &nbsp;&nbsp;↳ `u_cpu` | `ppc603e` | `9,296.4` | `5,930` | `43.0` | `3` |
| &nbsp;&nbsp;↳ `u_periph` | `m3_periph_top` | `2,635.4` | `3,121` | `4.0` | `3` |
| &nbsp;&nbsp;↳ `u_bus` | `m3_bus` | `858.8` | `848` | `0.0` | `0` |
| &nbsp;&nbsp;↳ `u_r3d_host` | `m3_r3d_host` | `188.7` | `224` | `1.0` | `0` |
| ↳ `u_bankb` | `m3_bankb_axi` | `1,434.3` | `1,897` | `0.0` | `0` |
| ↳ `u_capture` | `m3_fvc1_capture` | `369.7` | `570` | `3.0` | `1` |
| ↳ `u_loader` | `m3_de25_loader` | `275.1` | `189` | `0.0` | `0` |
| `u_emif` | `model3_emif_b` | `743.9` | `1,626` | `8.0` | `0` |
| `u_cal` | `axil_driver_calibration` | `48.3` | `102` | `0.0` | `0` |
| `auto_fab_0` | `alt_sld_fab_0` | `55.4` | `76` | `0.0` | `0` |

## 4-Corner Timing Closure (`sta.summary`, `sta.rpt`)

All 4 corners (`Slow fix4 100C`, `Slow fix4 0C`, `Slow fix4a 0C`, `Fast fix4 0C`) pass with **`0` failing endpoints** and **`TNS = 0.000`**.

| Clock / Check | Worst Slack | TNS | Worst Corner |
| --- | ---: | ---: | --- |
| **Fmax (`fabric_pll\|iopll_0_outclk0`)** | **`109.47 MHz`** | — | `Slow fix4 0C Model` |
| Setup (`fabric_pll\|iopll_0_outclk0`, 100 MHz) | `+0.865 ns` | `0.000` | `Slow fix4 0C Model` |
| Setup (`board_ref50`, 50 MHz) | `+15.598 ns` | `0.000` | `Slow fix4 0C Model` |
| Hold (`fabric_pll\|iopll_0_outclk0`) | `0.000 ns` | `0.000` | `Slow fix4 100C Model` |
| Hold (`board_ref50`) | `+0.099 ns` | `0.000` | `Fast fix4 0C Model` |
| Hold (`emif_lpddr4b phy_clk_0`) | `+0.376 ns` | `0.000` | `Fast fix4 0C Model` |
| Recovery (`fabric_pll\|iopll_0_outclk0`) | `+7.904 ns` | `0.000` | `Slow fix4 0C Model` |
| Recovery (`board_ref50`) | `+18.060 ns` | `0.000` | `Slow fix4 0C Model` |
| Removal (`fabric_pll\|iopll_0_outclk0`) | `+0.211 ns` | `0.000` | `Fast fix4 0C Model` |
| Removal (`board_ref50`) | `+0.222 ns` | `0.000` | `Fast fix4 0C Model` |
| Minimum Pulse Width (all 19 clocks) | `>= +0.231 ns` | `0.000` | `Slow fix4 0C Model` |

*(The single unconstrained clock reported by TimeQuest is `altera_reserved_tck`, Quartus's internal JTAG clock for `loader_jtag`; all fabric, reference, and EMIF clocks are constrained.)*
