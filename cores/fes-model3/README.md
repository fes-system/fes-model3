# Sega Model 3

A from-scratch Sega Model 3 core for FES on DE25-Nano (`fes.model3`).

Status: sealed DE25-Nano Step 1.0 package running *Virtua Fighter 3* (`vf3`),
*Virtua Fighter 3 Team Battle* (`vf3tb`), and *Sega Bass Fishing Deluxe*
(`bassdx`) at 60 fps with live dual-SCSP + shared `m68000` audio
(44.1→48 kHz), 93C46 EEPROM and Backup RAM persistence, and 8-channel ADC
controls. Step 1.5 bring-up is in progress (`M3L1` `CFG` `0xA8` `step15` bit
and Step 1.5 JTAG IDCODEs are on `main`, #42).

See the top-level [README.md](../../README.md) for the directory map, and the
historical [Step 1.0 design study for DE25-Nano](docs/step1-design-study.md).
