# Sega Model 3 Step 1.0 Mainboard Peripherals RTL (M3a)

Clean-room SystemVerilog implementations of the Sega Model 3 Step 1.0 mainboard
peripherals (excluding the PowerPC 603e core, Real3D renderer, and sound board).

All RTL and testbenches are original and licensed under `GPL-3.0-or-later`.
Supermodel and MAME were used only as behavioural references; no code or ROM
data is copied or included.

## Modules

| Module | Purpose |
| --- | --- |
| `m3_sdpram.sv` | Simple dual-port registered-read RAM primitive (Agilex 5 M20K). |
| `m3_tilegen.sv` | 4-layer 4bpp/8bpp Tilegen, line scroll, screen-space stencil mask (incl. mask-switch quirk), Pair A/B color offsets, 424-line raster timer, and 2D/3D straight-alpha compositor (`2× 1024×32` M20K line buffers with alternating row pages and 8-bit generation tags). |
| `m3_53c810.sv` | NCR 53C810A initiator-mode SCRIPTS DMA (`MEMORY MOVE`, `JUMP`/`CALL`/`RETURN`, `INT`/`INTFLY`, `RMW`/register moves, `ISTAT.SRST`, `DSTAT` clear-on-read, and the Step 1.0 `vf3` write-`DSP`-then-`DCNTL=0x14` single-step quirk). |
| `m3_r3d_dma.sv` | Step 2.0 Real3D DMA controller and command register interface (`0xC200_0000..0xC200_00FF`), sharing the DMA master port and IRQ with `m3_53c810` via locked round-robin arbitration. |
| `m3_mpc105.sv` | Motorola MPC105/MPC106 PCI bridge (Address Map B, Dev 0 MPC105 `0x00011057` / MPC106 `0x00021057` in 1 M20K, Dev 13 Real3D Mercury/Pro-1000, Dev 14 NCR 53C810A `0x00011000`, Dev 16 Step 2.0, direct `0xF8FFF000` writes for Step 1.x). |
| `m3_jtag.sv` | IEEE 1149.1 TAP FSM and 10-device Step 1.x / 17-device Step 2.x daisy chain (`Jupiter`, `Mercury`, `Venus`, `Earth0..1`, `3D-RAM 0..7`, `Mars00..01`, `Mars10..11`), Step 2.1 Jupiter `0x516C_7057` / Earth `0x516C_5057` IDCODEs, modewords (`block_culling`, `sun_clamp_en`), and Mercury 57-bit `IR=0x09` config register. |
| `m3_sec_5881.sv` | Sega `315-5881` counter-mode stream cipher and VLC line decompressor (`0xF01A_0000..0xF01A_003F` / `0xFE1A_0000`, 2 M20Ks, 0 DSPs; disabled when `sec_key == 0`). |
| `m3_io_5649.sv` | Sega `315-5649` I/O controller + built-in `93C46` 64×16 serial EEPROM (1 M20K + 64-bit written mask, host preload/readback port) + optional simulated `CSkiBoard` (`cfg_ski`, `CFG` bit 4) for *Ski Champ* (`0xCF..0xCC` init -> `0x80` -> `0xD0..0xDF` mode replies). |
| `m3_rtc_72421.sv` | Epson RTC-72421 BCD clock with leap-year rollover and `0x03` battery-OK byte `+1`. |
| `m3_usart_8251.sv` | NEC uPD71051 / Intel 8251 MIDI USART with `TxRDY` hold-clear timer (IRQ `0x40`) and 16-byte TX FIFO. |
| `m3_sys_regs.sv` | Mainboard system registers (`0x08` active-low CROM bank, `0x0C`/`0x10` JTAG TAP, `0x14`/`0x18` IRQ mask/pending/W1C + Tilegen ack, `0x1C` status) and unmasked `scsi_irq -> ppc_int_n` OR. |
| `m3_periph_top.sv` | Out-of-context integration wrapper instantiating all 10 peripherals. |

## Simulation

```sh
cd cores/fes-model3/sim/periph
make test
```

Tilegen requests only the pattern words intersecting the visible part
of a tile pair. While it issues pixels from one word to the palette it
can fetch the next. A single holding register absorbs an early response.
The fetch position stays fixed until the emitter accepts the word.
The emitter keeps its own X position, colour offset selection and priority.
This preserves the last pixels when the next pair already selects another
layer. The DE25 palette takes one request per clock. With an external
palette, the emitter advances on acknowledgement.

Targets: `lint` (all 12 modules, `-Wall`, 0 warnings), `test-tilegen`, `test-53c810`, `test-ski`, `test-periph`.
Out-of-context Agilex 5 fit results live in
[`cores/fes-model3/fit/periph/RESULTS.md`](../../fit/periph/RESULTS.md).
