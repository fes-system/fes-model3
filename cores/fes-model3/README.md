# Sega Model 3

A from-scratch Sega Model 3 core for FES on DE25-Nano (`fes.model3`).

Status: sealed DE25-Nano package (`150.0 MHz` `ppc_clk` / `100.0 MHz`
`machine_clk` synchronous `3:2` IOPLL split via `m3_ppc_bridge.sv`) supporting:
- Step 1.0: *Virtua Fighter 3* (`vf3`), *Virtua Fighter 3 Team Battle*
  (`vf3tb`), and *Sega Bass Fishing Deluxe* (`bassdx`) at 60 fps with live
  dual-SCSP + shared `m68000` audio (44.1→48 kHz), 93C46 EEPROM and Backup RAM
  persistence, and 8-channel ADC controls.
- Step 1.5: *Virtua Striker 2* (`vs215`) via dynamic `M3L1` `CFG` `0xA8`
  `step15` (`PVR=0x00060103`, `HID1=0xC000_0000` default, `2400` retires/line
  with `1:6` TB pacing, and Step 1.5 Real3D switches).

See the top-level [README.md](../../README.md) for the directory map, and the
historical [Step 1.0 design study for DE25-Nano](docs/step1-design-study.md).
