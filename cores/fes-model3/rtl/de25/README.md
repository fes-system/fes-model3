# DE25-Nano Platform Shell (`m3_de25_system`)

Clean-room Sega Model 3 Step 1.0 platform shell targeting the Terasic DE25-Nano (`A5EB013BB23BE4SCS`).

Uses FES's shared CPU-based HDMI system (`de25-video-tiers.md` Option 2 / `cpu-hdmi-capture-path.md`): the FPGA emits raw `FVC1` (`BGRX8888`) `496×384` frames into the 3×2 MiB HPS DDR capture window via a 128-bit Avalon-MM write master (`fes_de25_hps_window_capture` -> `F2SDRAM` -> `CpuHdmiWorker` -> `fes_de25_min_scanout` -> ADV7513). This keeps 100% of LPDDR4 Bank B bandwidth available for Model 3 compute/rendering, avoids custom FPGA HDMI scanout/CDC logic, and enables Cortex-A76 NEON scaling, CRT effects, Tenfoot overlays, and FogCast network streaming.

## Modules

- `m3_bankb_axi.sv`: Unified 256-bit AXI4 bridge & arbiter targeting FPGA LPDDR4 Bank B (256 MiB window zero-extended to 30-bit EMIF address). Serves all 9 `model3_sys` memory ports with rotating round-robin arbitration, BE64↔LE64 swapping on `sys_mem`, guest ROM write protection, 1-line (32-byte) coherent read-hit buffers on `sys_mem`/`r3d_mem`/`fb_scan`/`tg_vram`/`tg_pal`, plus host `ldr`.
- `m3_fvc1_capture.sv`: Synchronous 100 MHz `FVC1` (`BGRX8888`) raw-frame DDR capture writer (`496×384`, 3×2 MiB slots at word offset `0x000A_0000` / byte `0x00A0_0000`, stride `200` 128-bit words = `3,200` B/row, 4 KiB burst boundary splitting, `TRAILER+3` stripe watermark every 16 lines, slot-0 `TRAILER+4` `"RAST"` beacon).
- `m3_de25_loader.sv`: 32-bit Avalon-MM host loader, hardware zero-clear FSM (`CLR!` over Main RAM + GFX RAM while preserving ROMs and Backup RAM), board input/EEPROM registers, and live telemetry.
- `m3_de25_system.sv`: Single-clock (100 MHz) top-level wrapper integrating `model3_sys`, `m3_bankb_axi`, `m3_fvc1_capture`, and `m3_de25_loader`.

## LPDDR4 Bank B Memory Map (256 MiB)

| Base | Size | Region | Guest Access |
| --- | --- | --- | --- |
| `0x0000_0000` | 8 MiB | Main RAM (`sys_mem` reg 0) | R/W (BE64↔LE64) |
| `0x0080_0000` | 8 MiB | Fixed CROM (`sys_mem` reg 1) | R/O |
| `0x0100_0000` | 128 KiB | Backup RAM (`sys_mem` reg 3) | R/W (BE64↔LE64) |
| `0x0140_0000` | 1 MiB | Tilegen VRAM (`tg_vram`) | R/W |
| `0x0150_0000` | 128 KiB | Tilegen Palette (`tg_pal`) | R/W |
| `0x0180_0000` | 4 MiB | Real3D Internal FB (`16 B/px` slot) | R/W |
| `0x0200_0000` | 4 MiB | Real3D `cull_lo` (`r3d_mem` reg 0) | R/W |
| `0x0240_0000` | 1 MiB | Real3D `cull_hi` (`r3d_mem` reg 1) | R/W |
| `0x0280_0000` | 4 MiB | Real3D `poly_ram` (`r3d_mem` reg 2) | R/W |
| `0x02C0_0000` | 1 MiB | Real3D `tex_fifo` (`r3d_mem` reg 4) | R/W |
| `0x0300_0000` | 8 MiB | Real3D Texture RAM (`tex_wr` / `tc_mem`) | R/W |
| `0x0400_0000` | 32 MiB | Real3D VROM (`r3d_mem` reg 3) | R/O |
| `0x0800_0000` | 128 MiB | Banked CROM (`sys_mem` reg 2) | R/O |

## Avalon-MM Host Map (`host_address[28:0]`)

- `host_address[28] == 0`: 256 MiB Bank B aperture (R/W while `!running && !clear_active`; R/O while `running`).
- `host_address[28] == 1`: Register page (`0x00` ID `"M3L1"`, `0x04` STATUS, `0x08` CMD `"RUN!"`/`"STOP"`/`"CLR!"`, `0x0C` CLEAR_STATUS, `0x10` CAP_INFO, `0x14` CAP_SEQ, `0x18..0x30` telemetry, `0x34..0x3C` I/O, `0x40..0x44` 93C46 EEPROM, `0x48` CAP_DROPPED). Note: `EEP_CTRL`/`EEP_DATA` operates when `running == 1` (outside `guest_rst`).
