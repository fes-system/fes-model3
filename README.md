# fes-model3

A from-scratch Sega Model 3 core for [FES](https://github.com/fes-system/fes).
It is not a fork or a port.

Step 1.0, Step 1.5, Step 2.0, and Step 2.1 run on DE25-Nano (`A5EB013BB23BE4SCS`) as a native core
family repository with a sealed package (`fes.model3`). A single 3-output
DE25 IOPLL (`boards/de25nano/model3/model_clocks.py`, `1500 MHz` VCO from
`CLOCK1_50`) drives `100.0 MHz` `machine_clk`, `12.295082 MHz`
`machine_audio_clk`, and `150.0 MHz` `ppc_clk` through the synchronous `3:2`
FF-to-FF `m3_ppc_bridge.sv` bridge with zero false paths.

Supported titles on DE25-Nano:
- Step 1.0: *Virtua Fighter 3* (`vf3`), *Virtua Fighter 3 Team Battle*
  (`vf3tb`), and *Sega Bass Fishing Deluxe* (`bassdx`) target 57.52 Hz with 60 Hz
  presentation, live dual-SCSP + shared `m68000` audio (44.1→48 kHz),
  93C46 EEPROM and Backup RAM persistence, and 8-channel ADC controls.
- Step 1.5: *Virtua Striker 2* (`vs215`, `vs215o`, `vs29815`, `vs29915`),
  *Scud Race* (`scud`, `scudau`, `scuddx`), *Scud Race Plus* (`scudplus`,
  `scudplusa`), *Le Mans 24* (`lemans24`), and *The Lost World: Jurassic Park*
  (`lostwsga`, `lostwsgp`) via dynamic `M3L1` `CFG` `0xA8` `step15` selection
  (`PVR=0x00060103`, `HID1=0xC000_0000` default and Step 1.5 Real3D switches).
- Step 2.0: *Virtua Striker 2* (`vs2`) and encrypted *Virtua Striker 2 '98*
  (`vs298`, `315-5881` key `0x29234e96`) via dynamic `M3L1` `CFG` `0xA8` bit 1
  (`step20`) selection (MPC106 PCI bridge at `0xFEC0_0CF8`/`0xFEE0_0CFC`,
  17-device JTAG chain, `0xC200_0000` Real3D DMA + command interface,
  `PVR=0x0007_1202`, `HID1=0x6000_0000`, `0xC0` SCSI unmapped, and Step 2.0
  unlit polygon shading).
- Step 2.1: Encrypted *Virtua Striker 2 '99.1* / *'99* (`vs2v991`, `vs299`,
  `vs299a`, `vs299j`, `315-5881` key `0x29222ac8`) via dynamic `M3L1` `CFG`
  `0xA8` bit 2 (`step21`) and `SEC_KEY` `0xAC` selection (Step 2.1 Jupiter
  `0x516C_7057` / Earth `0x516C_5057` JTAG IDCODEs, `315-5881` counter-mode
  stream cipher + VLC line decompressor at `0xF01A_0000` / `0xFE1A_0000`, and
  128 KiB Security RAM at `0xF018_0000..0xF019_FFFF` mapped to Bank B
  `0x0102_0000..0x0103_FFFF`).
- 64 MiB Real3D VROM and simulated `CSkiBoard`: `M3L1` `CFG` `0xA8` bit 3
  (`cfg_vrom64`) enables 24-bit Real3D VROM word addressing with the upper
  32 MiB staged via host cursor `0x2000_0000..0x21FF_FFFF` to Bank B
  `0x1000_0000..0x11FF_FFFF` (guarded from Tilegen palette snooping; wrapped to
  `0x0400_0000..0x05FF_FFFF` when `cfg_vrom64 == 0`). `CFG` `0xA8` bit 4
  (`cfg_ski`) enables the simulated `CSkiBoard` drive board response on
  `315-5649` for *Ski Champ* (`skichamp`). Supports non-MPEG 64 MiB-VROM Step
  2.0 / 2.1 titles (`fvipers2`, `oceanhun`, `lamachin`, `eca`, `harley`,
  `von2`, `skichamp`, `magtruck` and clones).
- DSB2 MPEG sound board: *Sega Rally 2* (Step 2.0), and *Daytona USA 2*,
  *Daytona USA 2 - Power Edition*, *Star Wars Trilogy Arcade*, *Spikeout* and
  *Spikeout Final Edition* (Step 2.1).

All steps use the same 150 MHz CPU clock and 100 MHz machine clock.
Tilegen advances every 4,100 machine clocks, even during CPU stalls or
power saving. Its 424 lines give a 17.384 ms frame (57.52 Hz). Display
refresh and the rate of completed 3D scenes are measured separately.
The guest timebase and decrementer run at 16.5 MHz in every mode.

The package is pinned in
[fes-distribution](https://github.com/fes-system/fes-distribution) and
published on the nightly catalog, for the DE25-Nano only.

| Directory | Contents |
| --- | --- |
| `fes/` | Native core family contract (`core.toml`, `core.mk`) |
| `boards/de25nano/model3` | Sealed DE25-Nano Quartus Pro 26.3 package build, SDC, and signoff bases |
| `cores/fes-model3/docs` | Initial feasibility design study (historical context) |
| `cores/fes-model3/rtl/ppc603e` | Standalone PowerPC 603e core (integer, IEEE FP64 FPU, MMU, 16 KiB I/D caches) |
| `cores/fes-model3/rtl/real3d` | Real3D Pro-1000 geometry, texture cache/upload, and rasterizer pipeline |
| `cores/fes-model3/rtl/periph` | Tilegen, NCR 53C810A SCSI DMA, Real3D DMA, MPC105/106 PCI bridge, JTAG, `315-5881` security board, `315-5649` I/O + 93C46, RTC, USART, system regs |
| `cores/fes-model3/rtl/sound` | Dual-SCSP sound board (with shared `m68000` pinned via `fes_ref`) and 44.1→48 kHz resampler |
| `cores/fes-model3/rtl/sys` | Integrated `model3_sys` top level, bus fabric, and Real3D host interface |
| `cores/fes-model3/rtl/de25` | DE25-Nano LPDDR4 Bank B AXI bridge, FVC1 video capture, and `M3L1` HPS loader |
| `cores/fes-model3/sim` | Verilator simulation suites (`ppc603e`, `real3d`, `periph`, `sound`, `sys`, `de25`) |
| `cores/fes-model3/fit` | Out-of-context and DE25-Nano Quartus Pro 26.3 fit flows and results |

Model 3 ROM sets are not part of this repository and must not be committed to
it.

## Licence

GPL-3.0-or-later, the same as fes. See [LICENSE](LICENSE).
