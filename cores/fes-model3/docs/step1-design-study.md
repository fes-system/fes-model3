# Sega Model 3 Step 1.0 on DE25-Nano: Design Study

> **Historical document (24 December 2026).** Kept for context on the initial
> feasibility analysis. Step 1.0 is now implemented as a sealed DE25-Nano
> package (`fes.model3`) running *Virtua Fighter 3* (`vf3`), *Virtua Fighter 3
> Team Battle* (`vf3tb`), and *Sega Bass Fishing Deluxe* (`bassdx`) at 60 fps
> with live audio and persistence. See the repository
> [README.md](../../../README.md) for current status.

**Status at time of writing:** initial feasibility study (24 December 2026).
No RTL, no simulation, no Quartus fit yet.

**Reference snapshots inspected (read-only; behaviour described in our own words):**

- Supermodel `1e71a7730b90ceb493cc11836872ba0bf4425ed2` (`Config/Games.xml`,
  `Src/Model3/*`, `Src/Graphics/New3D/*`, `Src/Sound/SCSP.cpp`)
- MAME `6065dea60b64442a9a64076c61c2093893e6d400` (`src/mame/sega/model3.cpp`,
  `src/mame/sega/model3.h`, `src/mame/sega/model3_v.cpp`)
- FES `origin/main` (`4df4b0882`) and two real DE25-Nano Dreamcast Quartus Pro
  26.3 fit reports (`dreamcast-city-cache-9a087c88` and `fes-dc-puzzle6-1223`)

---

## 1. Verdict

**Still "hard", not "not possible" — but ALM margin on DE25-Nano is razor-thin.**
Neither memory capacity nor Bank B bandwidth rules out Model 3 Step 1.0 on the
`A5EB013BB23BE4SCS` (`46,800` ALMs, `358` M20Ks, `188` DSP blocks, 1 GiB FPGA
LPDDR4 Bank B, 128 MiB board SDRAM). What *can* kill it is **logic area**:
real FES Dreamcast fits already consume **46,234 ALMs (99%)** and **46,578 ALMs
(100%)** on this exact chip *without* hardware transform-and-lighting, an FP64
FPU, a 4-layer Tilegen, a 68EC000 + dual SCSP sound board, or a 53C810 DMA
engine. A parallel, Dreamcast-style Holly pipeline plus a naive PowerPC 603e
will not fit (~50,000–65,000 ALMs). Step 1.0 fits on DE25 only with an
area-folded design: a scalar in-order 66 MHz PPC 603e with a sequenced FP64
FPU, a time-multiplexed Real3D pipeline that shares FP32 math between T&L and
rasterisation (taking advantage of the lower 496×384 @ 57.52 Hz pixel rate),
and one time-multiplexed SCSP engine for both sound chips. **Single gating
risk:** combined ALM area of PPC 603e + FP64 FPU + Real3D (target ≤ ~36,000
ALMs so the shell, Tilegen, 53C810 and sound fit in the remaining ~10,800 ALMs).
**First gating experiment (M1):** build the scalar PPC 603e + sequenced FP64 FPU,
validate it in Verilator against QEMU's 603e, and run an out-of-context Quartus
Pro 26.3 fit on `A5EB013BB23BE4SCS`. If CPU+FPU exceeds ~9,000 ALMs, the pure
FPGA budget is blown unless Real3D is severely sequenced or sound moves to the
HPS Cortex-A76 (Section 8).

---

## 2. Step 1.0 Games

Source: Supermodel `Config/Games.xml` (`stepping == "1.0"`) and MAME
`src/mame/sega/model3.cpp` (`model3_10` / `getbass` machine configs, lines
6367–6374).

### Confirmed Step 1.0 sets

| Set | Title | Year | Parent | CROM | Banked CROM | VROM | Sound prg | Sound samples | Extra hardware | Inputs |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `vf3` | Virtua Fighter 3 (Rev D) | 1996 | — | 2 MiB | 64 MiB | 32 MiB | 0.5 MiB | 8 MiB | `Billboard` drive board (optional 64 KiB ROM) | `common`, `joystick1`, `joystick2`, `fighting` |
| `vf3a` | Virtua Fighter 3 (Rev A) | 1996 | `vf3` | 2 MiB | 64 MiB (from parent) | 32 MiB (from parent) | 0.5 MiB (from parent) | 8 MiB (from parent) | `Billboard` | same as `vf3` |
| `vf3c` | Virtua Fighter 3 (Rev C) | 1996 | `vf3` | 2 MiB | 64 MiB (from parent) | 32 MiB (from parent) | 0.5 MiB (from parent) | 8 MiB (from parent) | `Billboard` | same as `vf3` |
| `vf3tb` | Virtua Fighter 3 Team Battle | 1996/97 | `vf3` | 2 MiB | 64 MiB (16 MiB own + 48 MiB parent CROM1–3) | 32 MiB (from parent) | 0.5 MiB (from parent) | 8 MiB (from parent) | `Billboard` | same as `vf3` |
| `bassdx` | Sega Bass Fishing (USA, Deluxe) | 1997 | — | 2 MiB | 48 MiB | 32 MiB | 0.5 MiB | 8 MiB | none in `Games.xml` | `common`, `fishing` |
| `getbassdx` | Get Bass (Japan, Deluxe) | 1997 | `bassdx` | 2 MiB | 48 MiB (from parent) | 32 MiB (from parent) | 0.5 MiB (from parent) | 8 MiB (from parent) | none in `Games.xml` | `common`, `fishing` |
| `getbassur` | Get Bass (Japan, Upright) | 1997 | `bassdx` | 2 MiB | 48 MiB (from parent) | 32 MiB (from parent) | 0.5 MiB (from parent) | 8 MiB (from parent) | none in `Games.xml` | `common`, `fishing` |
| `getbass` | Get Bass (Japan, Standard) | 1997 | `bassdx` | 2 MiB | 48 MiB (from parent) | 32 MiB (from parent) | 0.5 MiB (from parent) | 8 MiB (from parent) | MAME `getbass`: KL5C80A16 I/O CPU (16 MHz, 64 KiB ROM region), `315-5296`, `315-5649`, AK93C45 EEPROM, AD7805 DAC | `common`, `fishing` |

Total ROM payload per game (excluding empty placeholder regions):

- **`vf3` / `vf3a` / `vf3c` / `vf3tb`:** **106.50 MiB** (106.56 MiB with
  optional 64 KiB `driveboard_program`). Note: in MAME's `ROM_START(vf3tb)`,
  `user1` reserves `0x8800000` (136 MiB) for address space, while the loaded
  ROMs are 2 MiB fixed CROM + 4×16 MiB banked CROM0–3 = 66 MiB total.
- **`bassdx` / `getbassdx` / `getbassur`:** **90.50 MiB**.
- **`getbass`:** **90.56 MiB** (adds 64 KiB `iocpu` ROM region for the
  KL5C80A16 fishing-rod controller board; MAME `model3.cpp`, `getbass()`).

**DSB1/DSB2 MPEG board on Step 1.0:** **No.** Checking every Model 3 entry in
Supermodel `Config/Games.xml` confirms zero Step 1.0 games declare
`<mpeg_board>`. In MAME, `ROM_START(vf3)`, `vf3tb`, `bassdx`, and `getbass`
all fill `cpu2` (Z80) and `dsb` with zeroes. DSB1 starts on Step 1.5 (`scud`);
DSB2 starts on Step 2.0/2.1 (`srally2`, `daytona2`, `swtrilgy`, `dirtdvls`,
`spikeout`).

**Security board (315-5881):** **No.** None of the Step 1.0 sets have an
encryption key.

**First target game:** `vf3` (or `vf3tb`). Standard digital joystick and
fighting buttons, no gun, wheel, or fishing rod I/O CPU, no DSB, no security
chip.

### Disputed / mentioned titles

| Title | Finding |
| --- | --- |
| *The Lost World: Jurassic Park* (`lostwsga`, `lostwsgp`) | **Step 1.5**, not Step 1.0. Confirmed in both Supermodel `Config/Games.xml` (`stepping=1.5`, `audio=QuadFrontRear`, `analog_gun1`/`analog_gun2`) and MAME `model3.cpp` (`lostwsga()` calls `model3_15()`). Note: it expects the 53C810 SCSI controller at `0xC1000000` (Supermodel `Model3.cpp` memory map comment). |
| *Boat Race GP* | **Unverified / no ROM set.** Mentioned by name only in MAME's embedded Guru-Readme comment block (`src/mame/sega/model3.cpp:132`). Neither Supermodel `Config/Games.xml` nor MAME's `GAME(...)` table contains a Model 3 *Boat Race GP* entry. The only `boatrace` driver in `mame/src/mame/sega/` is `speedbsk.cpp:532` (*Exciting Boat Race*, 1993, a different electromechanical board). Treat as out of scope. |

---

## 3. Hardware Inventory and Memory Map (Step 1.0)

Sources: Supermodel `Src/Model3/Model3.cpp`, `Real3D.h`, `Real3D.cpp`,
`TileGen.cpp`, `SoundBoard.cpp`, `53C810.cpp`, `MPC10x.cpp`, `JTAG.cpp`; MAME
`src/mame/sega/model3.cpp`.

### Clocks and Step 1.0 differences

| Subsystem | Clock / setting | Citation & notes |
| --- | --- | --- |
| PowerPC 603e core | **66 MHz** | Supermodel `Model3.cpp` `GetCPUClockFrequencyInHz()`; MAME `model3.cpp` `add_cpu_66mhz()` |
| PowerPC 603e bus | **66 MHz (1:1)** | MAME `model3.cpp` `add_cpu_66mhz()` (`set_bus_frequency(66000000)`). Note: MAME's Guru-Readme comment disputes Supermodel's 100 MHz figure for *Scud Race* PCB (`model3.cpp:106–112`), but both agree Step 1.0 is 66 MHz. |
| Pixel clock | **16 MHz** (`32 MHz / 2`) | MAME `model3.cpp` `add_base_devices()` (`set_raw(XTAL(32'000'000)/2, 656, 0, 496, 424, 0, 384)`) |
| Display timing | **496×384** active, **656×424** total, **57.524160 Hz** | Supermodel `Model3.cpp` `REFRESH_RATE_HZ`, `RunMainBoardFrame()` (25 top border + 384 active + 11 bottom border + 4 vsync = 424 lines); `TileGen.cpp:196` (512 generated px / 496 visible, 144 blanking, 41 µs/line) |
| Sound CPU (68EC000) | **11.2896 MHz** (`45.1584 MHz / 4`) | MAME `model3.cpp` `add_base_devices()` ("SCSP Clock / 2") |
| Dual SCSP (×2) | **22.5792 MHz** (`45.1584 MHz / 2`), 44.1 kHz output | MAME `model3.cpp` `add_base_devices()`; Supermodel `SCSP.cpp` (`srate = 44100`) |
| MIDI USART (uPD71051 / i8251) | **500 kHz** (16× 31.25 kbaud) | Supermodel `Model3.cpp` `RunPPC()` (`UART_CLOCK = 500000`) |
| RTC (RTC-72421) | **32.768 kHz** internal | MAME `model3.cpp` `add_base_devices()` |
| Real3D status counter | **33.33 MHz** (23-bit `tot_clks`) | Supermodel `Real3D.cpp` `Stat Packet` comment (unverified on silicon) |

### Step 1.0 quirks vs later steppings

- **PCI bridge is MPC105**, not MPC106 (`CONFIG_ADDR` at `0xF0800CF8`,
  `CONFIG_DATA` at `0xF0C00CF8`). Supermodel `Model3.cpp` header and
  `MPC10x.cpp`.
- **Real3D PCI ID is Mercury (`0x16C311DB`)**, vendor Sega (`0x11DB`).
  Supermodel `Real3D.h` `PCIID::Step1x`.
- **Single-word VROM texture port** at `0x90000000`. Step 1.0 accepts a single
  24-bit VROM word address; Step 1.5+ accepts a two-word (address, header)
  pair. Supermodel `Real3D.cpp` `Real3DConfig::Model3()` and
  `WriteTexturePort()`.
- **No Real3D DMA controller (`0xC2000000`).** Step 1.0 uses the **NCR 53C810**
  SCSI chip strictly in initiator mode as a memory-to-memory DMA engine (memory
  move, jump/call/return, interrupt instructions). Supermodel `53C810.cpp` notes
  a **VF3 quirk**: VF3 writes `DSP` (starting automatic execution) and *then*
  sets single-step mode expecting an interrupt, and relies on `INT` leaving
  `DSP` pointing at itself.
- **No NetBoard (`0xC0000000`–`0xC002FFFF`)** on Step 1.0 (Step 1.5+).
- **No 315-5881 security board (`0xF0180000`–`0xF01A003F`)** on Step 1.0
  (Step 2.x).
- **Real3D JTAG TAP** via system registers `0xF010000C` (write) and
  `0xF0100010` (read). Games read ASIC ID codes and write modewords (e.g.
  Mercury block-culling bit 2, Mars sun-clamp bit 18). Supermodel `JTAG.cpp`,
  `Model3.cpp` `WriteSystemRegister()`, `Real3D.cpp` `WriteJTAGModeword()`.

### PowerPC physical memory map (Step 1.0)

| Address range | Size | Device / notes | Citation |
| --- | --- | --- | --- |
| `0x00000000–0x007FFFFF` | **8 MiB** | Main work RAM | `Model3.cpp:42`, `model3.cpp` `model3_10_mem` |
| `0x84000000–0x8400003F` | 64 B | Real3D status + Line-of-Sight (LOS) registers (`reg 0`: done/ping-pong/clks; `reg 0x14–0x20`: 4× LOS floats) | `Model3.cpp:43`, `Real3D.cpp` `ReadRegister()` |
| `0x88000000–0x88000007` | 8 B | Real3D command port (`Flush()`) | `Model3.cpp:44`, `Real3D.cpp:52` |
| `0x8C000000–0x8C3FFFFF` | **4 MiB** | Real3D Culling RAM (Low) — also holds ping-pong update buffers | `Model3.cpp:45`, `Real3D.cpp:268` |
| `0x8E000000–0x8E0FFFFF` | **1 MiB** | Real3D Culling RAM (High) — viewport root at `0x800000` (word addr) | `Model3.cpp:46`, `Real3D.cpp:269`, `New3D.cpp:497` |
| `0x90000000–0x9000000B` | 12 B | Real3D VROM texture port (Step 1.0: 1-word VROM word addr) | `Model3.cpp:47`, `Real3D.cpp:1003` |
| `0x94000000–0x940FFFFF` | **1 MiB** | Real3D Texture FIFO | `Model3.cpp:48`, `Real3D.cpp:271` |
| `0x98000000–0x983FFFFF` | **4 MiB** | Real3D Polygon RAM (header says `980FFFFF`; `Real3D.h:69` & `343` confirm 4 MiB) | `Real3D.h:67–69` |
| `0xC0000000–0xC00000FF` | 256 B | NCR 53C810 SCSI/DMA registers (Step 1.x; PCI dev 14; IRQ wired to NMI) | `Model3.cpp:53,2847,2862` |
| `0xF0040000–0xF004003F` | 64 B | Sega 315-5649 I/O (controls, analog, EEPROM, Billboard) | `Model3.cpp:56`, `model3.cpp` `model3_board_mem` |
| `0xF0080000–0xF0080007` | 8 B | Sound board MIDI USART (i8251 / uPD71051) | `Model3.cpp:57`, `model3.cpp` `model3_board_mem` |
| `0xF00C0000–0xF00DFFFF` | **128 KiB** | Battery-backed SRAM | `Model3.cpp:58`, `Model3.cpp:2782` |
| `0xF0100000–0xF010003F` | 64 B | System registers (`0x08` CROM bank active-low, `0x0C`/`0x10` JTAG, `0x14` IRQ enable, `0x18` IRQ pending/ack) | `Model3.cpp:59,892–950` |
| `0xF0140000–0xF014003F` | 64 B | RTC-72421 | `Model3.cpp:60` |
| `0xF0800CF8–0xF0800CFF` | 8 B | MPC105 `CONFIG_ADDR` | `Model3.cpp:63` |
| `0xF0C00CF8–0xF0C00CFF` | 8 B | MPC105 `CONFIG_DATA` | `Model3.cpp:64` |
| `0xF1000000–0xF10F7FFF` | **992 KiB** | Tilegen pattern RAM (`0x00000–0xF5FFF` tiles, `0xF6000` line scroll, `0xF7000` line mask) | `Model3.cpp:65`, `TileGen.cpp:526,559` |
| `0xF10F8000–0xF10FFFFF` | **32 KiB** | Tilegen name tables (4 layers × 8 KiB) | `Model3.cpp:66`, `TileGen.cpp:542` |
| `0xF1100000–0xF111FFFF` | **128 KiB** | Tilegen palette RAM (total Tilegen RAM = `0x120000` = **1.125 MiB**) | `Model3.cpp:67`, `TileGen.cpp:62` |
| `0xF1180000–0xF11800FF` | 256 B | Tilegen registers (`0x08` ping-pong flip line, `0x20` priority/4bpp, `0x40`/`0x44` colour offsets, `0x60–0x6F` scroll/enable) | `Model3.cpp:68`, `TileGen.cpp:494–520`, `Model3.cpp:2249` |
| `0xF8FFF000–0xF8FFF0FF` | 256 B | MPC105 internal registers | `Model3.cpp:69` |
| `0xFF000000–0xFF7FFFFF` | **8 MiB** | Banked CROM window (selected by `~reg08 & 0xF`, 16 × 8 MiB = 128 MiB max) | `Model3.cpp:73,892–898` |
| `0xFF800000–0xFFFFFFFF` | **8 MiB** | Fixed CROM window (Step 1.0 populates 2 MiB EPRs + CROM0 mirror) | `Model3.cpp:74`, `model3.cpp` `ROM_START(vf3tb)` |

**Real3D private memories (not directly CPU-mapped):**

- **Texture RAM:** **8 MiB** — two `2048 × 1024 × 16-bit` sheets with
  hardware mipmap offsets (`mipXBase`, `mipYBase`) and tiled 8×8/8×4/8×2
  de-swizzle on upload. 8-bit textures are unpacked into 16-bit words
  (`Real3D.cpp:77,270,620–750`).
- **VROM:** **32 MiB** (Step 1.0 sets; up to 64 MiB slot in `Model3.cpp:2781`).
  Holds both 3D model geometry and source textures copied via the texture port.

**Sound board (68EC000) memory map** (MAME `model3.cpp` `model3_snd` vs
Supermodel `SoundBoard.cpp`):

- `0x000000–0x07FFFF`: SCSP1 RAM — **512 KiB** in MAME (`scsp1_map`).
  *(Discrepancy: Supermodel `SoundBoard.cpp:74–75,101–108` maps 1 MiB per SCSP,
  which exceeds the SCSP's standard 512 KiB address space; **unverified**
  whether Model 3 wires 512 KiB or 1 MiB — budget for 2×1 MiB in DDR, where it
  costs nothing.)*
- `0x100000–0x100FFF`: SCSP1 (master) registers.
- `0x200000–0x27FFFF`: SCSP2 RAM — **512 KiB** in MAME (`scsp2_map`).
- `0x300000–0x300FFF`: SCSP2 (slave) registers.
- `0x400001`: Sound control / sample ROM bank register (bit 4 switches upper
  8 MiB bank; exact banking is noted as not fully understood in
  `SoundBoard.cpp:29–55`).
- `0x600000–0x67FFFF`: Sound program ROM (**512 KiB**).
- `0x800000–0xFFFFFF`: Sample ROM window (**8 MiB** fixed on Step 1.0 games;
  up to 16 MiB total on later games).

**IRQ lines** (`Model3.cpp:80–97,2239–2260`): bit 0 `VD0`, bit 1 `VBL`
(asserted at start of line 383), bit 2 `VDP`, bit 3 `VGP`, bit 4 `NET`,
bit 6 `SND` (USART TxRDY/RxRDY with a 1,000-cycle hold-off after write).
53C810 SCSI asserts **NMI** (`Model3.cpp:2847`).

---

## 4. Block-by-Block DE25-Nano Budget

### Calibration from measured FES DE25-Nano fits

Device `A5EB013BB23BE4SCS`: **46,800 ALMs**, **358 M20Ks** (7,331,840 block
bits), **188 DSP blocks** (27×27, FP32-capable).

Measured Quartus Pro 26.3 Build 114 fits (not estimates):

| Reference design | ALMs / 46,800 | M20Ks / 358 | DSPs needed / 188 | Source |
| --- | --- | --- | --- | --- |
| Dreamcast `city-cache-9a087c88` (whole design, dry AICA) | **46,233.5 (99%)** | **182 (51%)** | **66 (35%; 87 used)** | `golden_top.fit.rpt` |
| Dreamcast `fes-dc-puzzle6-1223` (whole design, wet AICA + wave service) | **46,577.9 (100%)** | **352 (98%)** | **146 (78%; 177 used)** | `golden_top.fit.rpt` |
| — `system_cpu` (200 MHz SH-4 + peripherals; `cpu` alone 6,287 ALMs) | 8,502.9 | 40 | 16 | `puzzle6` entity table |
| — `renderer.frame` (Holly/PVR2, **no** hardware T&L) | 21,239.2 | 166 | 118 | `puzzle6` entity table |
| — — `raster` | 13,002.3 | 78 | 106 | `puzzle6` entity table |
| — — `regions` + `region_line` | 3,295.3 | 71 | 0 | `puzzle6` entity table |
| — — `decoder` + `binning` + `caption` + `modifiers` | 3,712.2 | 17 | 9 | `puzzle6` entity table |
| — `aica` (dry / wet DSP) | 2,737.7 / 4,228.1 | 16 / 29 | 7 / 12 | `city-cache` / `puzzle6` |
| — `vram` + `wave_service` | 865.0 / 4,034.5 | 7 / 70 | 0 | `city-cache` / `puzzle6` |
| — `soc_inst` (HPS shell + scanout + bridges) | 3,260.1 / 2,646.6 | 24 / 32 | 0 | `city-cache` / `puzzle6` |
| — `emif_lpddr4b` + `wave_phy` + `guest_audio` | 903.4 / 955.8 | 8 / 7 | 1 | `city-cache` / `puzzle6` |
| pc386 DE25 shell S3 (`486sx`) | 41,408 (88%) | — | — | `fes` `docs/validation/2026-11-20-de25-pc386-shell-s3/signoff.md` |
| x87 envelope (`fes_x87_core`, 4 seeds) | 40,986 (88%) | — | 42 | `fes` `docs/validation/2026-11-16-de25-x87-envelope/summary.md` |
| PR shell static base (`pr_base_b2`) | 5,168 (11%) | 4 | 0 | `fes` `docs/design/de25-video-tiers.md` |
| PR personas: `pcxt` / `atari-st` / `pc286` (total incl. shell) | 14,447 / 14,384 / 22,904 | 191 / 16 / 86 | 0 / 4 / 14 | `fes` `sources/misteross/boards/de25nano/hdmi_pr_shell/README.md` |

*Note on `fx68k` / `fes-amiga`:* `fes` uses `fx68k` in `fes-atari-st` (14,384 ALMs total *including* the 5,168-ALM PR shell, glue, YM2149, MFP/ACIA, video, and SDRAM), and `fes-amiga` has not yet been through Quartus. A 68EC000 core is comfortably in the **~1,500–2,500 ALM** class.

### Step 1.0 area-folded budget estimate

These are **engineering estimates** for an area-optimised, first-principles
design — not a parallel clone of Holly. Ranges show low (aggressive
time-multiplexing) to high (moderate pipelining).

| Block | ALMs | M20K | DSP (27×27) | Clock | Basis of estimate |
| --- | --- | --- | --- | --- | --- |
| PPC 603e integer + MMU/BAT + 16K I$ / 16K D$ | 4,000–5,500 | 20–28 | 2–4 | 66 MHz | Scalar in-order core; far easier to close than 200 MHz SH-4 (`cpu` = 6,287 ALMs, 38 M20K). 32 KiB data+tag RAM ≈ 16–20 M20Ks. |
| IEEE FP64 FPU (incl. `fres`, `frsqrte`) | 2,500–3,800 | 2–4 | 12–18 | 66 MHz | Sequenced multi-cycle 53×53 mul from 4× 27×27 DSPs (Karatsuba/partial products), iterative div/sqrt, table+Newton `fres`/`frsqrte`. No parallel 80-bit queue needed. |
| MPC105 bridge + DDR/SDRAM arbiters + system regs + JTAG/RTC/I/O | 1,200–1,800 | 4–8 | 0 | 66 / 100 MHz | Minimal MPC105 config space + Bank B AXI arbiter + `315-5649` + RTC-72421 + i8251 + JTAG ID/modeword stub. |
| Real3D geometry & culling-tree traversal (FP32 T&L) | 5,000–7,000 | 12–20 | 20–32 | 100 MHz | **Extra vs Dreamcast.** Sequential/micro-sequenced FP32 engine: 4×4 matrix stack (256 deep ≈ 8 M20Ks), frustum/LOD cull, normal transform, directional + specular + spotlight lighting. |
| Real3D rasteriser (trilinear, microtex, fog, checkerboard, quads) | 9,000–13,000 | 40–70 | 48–72 | 100 MHz | Calibrated against Dreamcast `raster` (13,002 ALMs, 106 DSP) + `regions` (3,295 ALMs, 71 M20K). Scaled down via lower throughput (496×384 = 59% of 640×480), no modifier volumes/VQ/bumpmap/YUV, and simpler tile/bin buffers — **but** adds trilinear LOD + microtexture + scroll/ambient fog + quad/edge-AA. |
| Texture cache + upload de-swizzler | 1,500–2,500 | 16–32 | 0 | 100 MHz | 32–64 KiB set-associative M20K cache (16–28 M20Ks) for trilinear locality + 8×8/8×4/8×2 upload unpacker. |
| Tilegen (4 layers, line scroll/mask, palette, composite) | 1,500–2,200 | 12–18 | 0 | 100 MHz | 1.125 MiB VRAM+palette stays in DDR/SDRAM; M20K caches active linebuffer, line scroll/mask, and hot palette entries. |
| 68EC000 sound CPU | 1,500–2,500 | 0–2 | 0 | 11.3 MHz | `fx68k` class (GPL-3.0-or-later, already in `fes-common`). |
| 2× SCSP (single time-multiplexed engine) | 2,500–4,000 | 16–24 | 8–16 | 45.2 / 90.3 MHz | Calibrated against Dreamcast `aica` (dry 2,738 ALMs / 16 M20K / 7 DSP; wet 4,228 ALMs / 29 M20K / 12 DSP). AICA is SCSP's direct successor; 1 engine @ 2× slot rate serves both SCSPs (64 slots total). |
| NCR 53C810 SCRIPTS (initiator DMA subset) | 800–1,400 | 1–2 | 0 | 66 MHz | Only `MOVE MEMORY`, `JUMP`/`CALL`/`RET`, `INT`/`INTFLY`, and VF3's single-step quirk are needed (`53C810.cpp:47–55`). No SCSI bus state machine. |
| Shell, HPS bridge, scanout, HDMI, EMIF, SDRAM PHY, audio I2S | 3,500–4,500 | 32–42 | 1 | 50 / 100 MHz | Directly measured: `soc_inst` (2,647–3,260 ALMs, 24–32 M20K) + `emif_lpddr4b` (294 ALMs, 7 M20K) + `wave_phy` (440 ALMs) + `fes_video` (84–170 ALMs) + `guest_audio` (222 ALMs, 1 DSP). |
| **Total (pure FPGA)** | **33,000–48,200** | **155–254** | **91–143** | — | **Midpoint ~40,600 ALMs (87%)** if every block hits target; **upper end 48,200 (103%) overflows `46,800`!** |

**What this table really says:**

- **M20Ks and DSPs are fine** (roughly 43–71% of 358 M20Ks, 48–76% of 188 DSPs — leaving room for a larger texture cache or on-chip tile buffer!).
- **ALMs are the cliff.** Even our *area-folded* midpoint (~40,600 ALMs) is only ~6,200 ALMs below the hard 46,800 ceiling, and real Agilex 5 routing/congestion starts hurting timing closure above ~90% ALMs (~42,000 ALMs). Notice our estimate assumes Real3D T&L + raster together fit in **14,000–20,000 ALMs**, *smaller* than Dreamcast's `renderer.frame` (21,239 ALMs) despite adding hardware T&L. That is only achievable with aggressive time-multiplexing of FP32 units and a simpler tile/region unit. If it comes in at 25,000 ALMs instead, the whole design lands at ~49,000 ALMs and **does not fit**.
- **Optional `getbass` I/O CPU (KL5C80A16, Z80-derived):** another ~1,000–1,500 ALMs + 2 M20Ks if implemented in fabric (or trivial to handle in the HPS input shim if not).

---

## 5. Memory Placement and Bandwidth Budget

### Physical memory capacities and peaks

| Memory | Capacity | Bus / clock | Theoretical peak | Realistic sustained |
| --- | --- | --- | --- | --- |
| FPGA LPDDR4 Bank B | 1 GiB | 32-bit PHY; 256-bit AXI user port @ 100 MHz | 3,200 MB/s | ~1,900–2,400 MB/s |
| Board SDRAM | 128 MiB | 16-bit @ 100 MHz (CAS 2/3) or 112 MHz (CAS 3) (`fes` `ramtest_managed/README.md`) | 200 MB/s (100 MHz) | ~100–140 MB/s |
| HPS DDR (F2SDRAM) | shared OS window | AXI via `soc_inst` | lower; OS contention | bulk/staging only |
| On-chip M20K | 7.0 Mb (~895 KiB) | per-block dual-port | multi-TB/s | caches, line/tile buffers |

### Proposed data placement

| Region | Size (Step 1.0 max) | Memory | Rationale |
| --- | --- | --- | --- |
| Fixed + banked CROM | 66 MiB (`vf3`/`vf3tb`), 50 MiB (`bassdx`) | **FPGA Bank B** | CPU instruction/data fetch; fast bursts, fits easily |
| VROM (models + textures) | 32 MiB | **FPGA Bank B** | Geometry traversal + texture upload source |
| Main work RAM | 8 MiB | **FPGA Bank B** | Low latency for 66 MHz PPC 603e cache fills |
| Real3D Culling Lo/Hi + Poly RAM + Tex FIFO | 10 MiB (4+1+4+1) | **FPGA Bank B** | Shared with Real3D T&L and 53C810 DMA |
| Real3D Texture RAM (2× 2048×1024×16b) | 8 MiB | **FPGA Bank B** | High random read BW; backed by 32–64 KiB M20K cache |
| 3D Colour + Z framebuffer (496×384, double-buf optional) | ~0.9–1.9 MiB | **FPGA Bank B** (or on-chip tile buffer + colour-only in Bank B) | Colour + Z (~0.9 MiB per buffer at 32b colour + 32b Z) will **not** fit in M20K (0.87 MiB *total* across the entire FPGA) |
| Tilegen VRAM + name tables + palette | 1.125 MiB | **Board SDRAM** (or Bank B) | Sequential line fetches (26–49 MB/s) |
| Sound PRG + samples + 2× SCSP RAM | 10.5 MiB (0.5+8+2) | **Board SDRAM** | Isolates audio from Real3D bursts; fits easily in 128 MiB |
| Backup SRAM | 128 KiB | **Board SDRAM** or HPS-synced file | Low rate; persisted by host |

*(Total Bank B footprint: ~126 MiB of 1,024 MiB — under 13% full! Total board SDRAM: ~12 MiB of 128 MiB.)*

### Sustained bandwidth budget (496×384 @ 57.52 Hz = 10.96 MPixels/s)

Assumptions: 4× average overdraw (43.8 MP/s shaded), 8–12 texels/pixel for
trilinear mipmapping (×2 B/texel), 10k–20k triangles/frame (~256 B/poly
amortised incl. culling nodes/matrices).

| Client | Target | Raw / uncached | With cache / tiling | Basis |
| --- | --- | --- | --- | --- |
| PPC 603e (66 MHz, 16K/16K caches) | Bank B | 528 MB/s peak | **30–100 MB/s** | Typical cached 66 MHz RISC traffic |
| Real3D geometry (culling + poly + VROM) | Bank B | 150–300 MB/s | **40–100 MB/s** | 0.6–1.2M tris/s × 256 B; cached model/matrix reads |
| Real3D trilinear texel fetch | Bank B | 701–1,052 MB/s | **70–210 MB/s** | 80–90% hit rate in 32–64 KiB M20K tex cache |
| Real3D colour + Z RMW (immediate mode) | Bank B | 701 MB/s | **450–550 MB/s** | 43.8 MP/s × 16 B (colour R/W + Z R/W); early-Z helps |
| Real3D colour write (tile-buffered mode) | Bank B | 43.8 MB/s | **44 MB/s** | Final 496×384×4 B written once per frame; Z stays in M20K |
| Tilegen (4 layers, 32 pairs × 384 lines) | Board SDRAM | 26–49 MB/s | **26–49 MB/s** | 4bpp (8 B/pair) to 8bpp (16 B/pair) + tilemap |
| Scanout (496×384 @ 57.52 Hz, RGB888/XRGB) | Bank B | 44 MB/s | **44 MB/s** | Single linear read pass |
| Sound (68EC000 + 2× SCSP + DSP) | Board SDRAM | 25–35 MB/s | **25–35 MB/s** | 64 voices @ 44.1 kHz + DSP ring + 68K fetches |
| VROM → Texture RAM uploads | Bank B | bursty | **5–20 MB/s** avg | Mostly at scene loads |

**Totals:**

- **Bank B (tile-buffered Real3D):** **~190–475 MB/s** vs **~1,900–2,400 MB/s**
  sustained (**4×–10× headroom**).
- **Bank B (immediate-mode Z in DDR):** **~640–1,025 MB/s** vs
  **~1,900–2,400 MB/s** sustained (fits, **2×–3× headroom**, but tight on
  latency for PPC fetches unless arbitrated carefully).
- **Board SDRAM:** **~51–84 MB/s** vs **~100–140 MB/s** sustained (if
  Tilegen sits in SDRAM it's ~60–75% full; moving Tilegen to Bank B leaves
  board SDRAM almost exclusively for sound at ~25–35%).

---

## 6. Real3D Internal Architecture Choice

Games never see Real3D's internal rasterisation architecture — only the
status/ping-pong bits, the four **Line-of-Sight (LOS)** readback floats, and
the displayed picture.

### Framebuffer readback and blending semantics found in Supermodel

1. **No general framebuffer readback.** Across all of `Src/Graphics/New3D/`,
   there is exactly one `glReadPixels` call (`New3D.cpp:1820`, inside
   `ProcessLos()`). It reads **one pixel of depth+stencil** per priority layer
   (up to 4 pixels/frame) at `(losPosX, losPosY)` and returns a float with bit
   0 marking sky vs geometry (`Real3D.cpp` `ReadRegister()` regs `0x14–0x20`).
   Games do not read RGB colour pixels back.
2. **Single-pass checkerboard translucency.** As documented in
   `R3DFrameBuffers.h:29–35` and `R3DShaderCommon.h:350–368`, the real Real3D
   drew *everything in one pass* in the game's submission order. Translucent
   pixels wrote only on half of a checkerboard pattern (plus a marker bit), and
   the scanout anti-aliasing filter blended adjacent pixels. That means **no
   per-pixel sorted alpha-list memory** (unlike Dreamcast's translucent ISP) is
   required to match Real3D behaviour!
3. **Priority layers and overlay.** Four priority levels (`0..3`), each with an
   optional high-priority overlay pass that clears Z+stencil between passes
   (`New3D.cpp:540–558`).
4. **Fog layers.** Ambient and scroll fog draw *behind* the 3D scene before
   priority 0 (`New3D.cpp:530–531`).

### Decision: Tile-buffered vs immediate-mode Z

| Criterion | Immediate-mode Z in Bank B | Tile-buffered (e.g. 32×32 tiles in M20K) |
| --- | --- | --- |
| Bank B bandwidth | ~640–1,025 MB/s (RMW colour+Z) | **~190–475 MB/s** (saves 400–500 MB/s) |
| Tile buffer M20K cost | 0 | 32×32 × (32b colour + 32b Z + 8b mark) = 72 Kb ≈ **4–6 M20Ks** |
| Binning logic + lists | **0 ALMs, 0 M20Ks** | ~1,500–3,500 ALMs + ~20–40 M20Ks (plus DDR bin spill) |
| LOS readback | Read 4 pixels from Z in Bank B | Capture LOS while draining the tile that contains `(losPosX, losPosY)` |
| Complexity | Much simpler; matches single-pass order trivially | Extra binning stage, vertex-list spill handling |

**Recommendation for Step 1.0:** Start with **immediate-mode Z in Bank B**
(with a tiny 4–8 KiB write-back pixel cache or 2×2/4×4 tile cache to coalesce
bursts into 256-bit AXI beats). Unlike Dreamcast, **Model 3 does not need
tile-based deferred rendering for correctness**, Bank B has 2×–3× headroom even
in immediate mode, and skipping the binner saves **~1,500–3,500 ALMs and
20–40 M20Ks** on a chip where ALMs are the #1 bottleneck. Move to a tile buffer
only if real VF3 scenes stall Bank B.

---

## 7. Showstopper Review

| Candidate | Evidence | Verdict |
| --- | --- | --- |
| **Logic area (46,800 ALMs)** | Real Dreamcast fits hit **46,234 (99%)** and **46,578 (100%)** ALMs *without* T&L, FP64, Tilegen, 68K+2×SCSP, or 53C810. Folded Step 1.0 midpoint is ~40,600 ALMs (87%), upper bound ~48,200 (103%). | **Risk (top gating)** |
| **M20K blocks (358)** | Folded budget ~155–254 M20Ks (43–71%). Dreamcast `puzzle6` hit 352 only because of 71 M20Ks in `regions`/`region_line` + 44 in `vram` + 26 in `wave_service`. Avoiding full binning keeps M20K comfortable. | **Fine / Watch** |
| **Bank B bandwidth & latency** | 100 MHz × 256-bit AXI = 3,200 MB/s peak (~1.9–2.4 GB/s sustained). Even immediate-mode Z totals ~0.64–1.03 GB/s. Requires burst coalescing so PPC cache fills aren't starved. | **Fine** |
| **FP64 PowerPC FPU** | PPC 603e mandates IEEE FP64 + `fres`/`frsqrte`. Sequenced 53×53 mul over 4× 27×27 DSPs fits (~2.5–3.8k ALMs, 12–18 DSPs). Full IEEE corner-case compliance (denorms, NaNs, exact rounding) adds verification work. | **Risk** |
| **Real3D documentation gap** | No gate-level spec exists. Supermodel is HLE (OpenGL shaders, approximate culling/LOD/lighting/texture wrapping; see `Real3D.cpp` and `R3DShaderCommon.h` comments). Hardware quirks (fog, specular, translator map, edge-AA, `tot_clks`, status bits) will need iterative debugging per game. | **Risk** |
| **53C810 SCRIPTS DMA** | Model 3 uses initiator-mode DMA subset only (move, jump/call/ret, int). Small RTL (~0.8–1.4k ALMs). Must reproduce VF3's write-DSP-then-single-step quirk (`53C810.cpp:36–51`). | **Fine** |
| **57.52 Hz vs fixed 720p60** | Native refresh is **57.524160 Hz** (`496×384`). Showing on fixed 720p60 drops/repeats a frame every ~0.4 s (noticeable in fighters/scrolls). A custom 57.52 Hz HDMI mode or VRR/ADV7513 PLL mode needs display-pipeline support if tear-free/judder-free output is required. | **Accepted for M1** |
| **ROM delivery (90–107 MiB)** | Dreamcast diagnostic uses JTAG + LW-bridge mailbox. Production needs a Linux/agent path to stream ~107 MiB into FPGA Bank B (via DMA/F2SDRAM/loader bridge) before releasing PPC reset. | **Risk (integration)** |
| **Frame pacing & IRQ timing** | Games poll Real3D ping-pong bit (flipped at Tilegen reg `0x08` line, typically 238–239) and rely on `IRQ2` at line 383 start (`Model3.cpp:2249–2260`). Real3D must finish rendering within 1 frame or emulate ping-pong backpressure cleanly. | **Risk** |
| **DSB1/DSB2 MPEG board** | Zero Step 1.0 games have `<mpeg_board>` in `Games.xml` or real DSB ROMs in MAME. Not needed until Step 1.5 (`scud`). | **Fine (Step 1.0)** |
| **Input devices (fishing rod)** | `vf3`/`vf3tb` need only standard digital joystick + buttons (plus optional Billboard). `getbass` needs a fishing-rod controller and a KL5C80A16 Z80-derived I/O CPU in MAME. | **Fine (`vf3`); Risk (`getbass`)** |
| **Reference licences** | Supermodel is **GPL-3.0** (compatible with `fes-model3`'s GPL-3.0-or-later). We still describe behaviour in our own words and write original RTL without pasting code. MAME Model 3 files are BSD-3-Clause (`model3_v.cpp:1`). | **Fine** |
| **ROM rights** | Commercial Sega ROMs cannot be committed or bundled. Tests use original synthetic programs/scenes. Users supply ROMs locally. | **Fine (policy)** |
| **Real3D `tot_clks` / JTAG / Billboard** | Games read Real3D timing word, shift JTAG ID/modewords (`JTAG.cpp`), and `vf3` lists a `Billboard` drive board. Stubbing JTAG IDs + modewords and ignoring Billboard works in Supermodel, **unverified** whether any VF3 revision checks Billboard feedback. | **Fine / Verify** |
| **8-bit texture unpack quirks** | `Real3D.cpp:702–735` documents odd row-swapping for 8-bit texture uploads. Easy to get wrong; must test against Supermodel dumps. | **Fine** |

No single candidate is an outright **blocker**. The study therefore keeps the
status as **"hard"**, with **logic area (46,800 ALMs)** as the one existential
threat to pure-FPGA fit.

---

## 8. Escape Hatches (Ranked)

If the M1/M4 Quartus fit exceeds ~42,000–44,000 ALMs or misses timing/bandwidth:

1. **Time-multiplex Real3D FP32 datapath.** Fold T&L, lighting, and rasteriser
   attribute interpolation onto one shared FP32 MAC/reciprocal cluster at
   100–133 MHz. At 496×384 @ 57.52 Hz, 100 MHz gives ~9.1 cycles/output pixel
   (vs ~5.4 on Dreamcast 640×480 @ 60 Hz).
2. **One shared SCSP engine** serving both master and slave (32+32 slots) at
   90.3 MHz (already assumed in Section 4; saves ~1,500–2,000 ALMs and ~10 M20Ks
   over two instances).
3. **Lower internal render clock / relaxed overdraw throughput** (e.g. 66–80 MHz
   Real3D if timing closure fights congestion above 90% ALMs; some heavy scenes
   slow down rather than overflow).
4. **Tile-buffered 32×32 colour+Z renderer** — only if Bank B *bandwidth* (not
   area) turns out to be the bottleneck; costs ALMs/M20Ks so do not enable by
   default.
5. **Drop to 16-bit internal colour buffer** (RGB565) — halves framebuffer RMW
   bandwidth and cache size with small visual delta on Step 1.0 arcade art
   (requires check against Supermodel output).
6. **Move sound subsystem (68EC000 + 2× SCSP) to the HPS Cortex-A76.** Frees
   **~4,000–6,500 ALMs**, **~16–26 M20Ks**, and **~8–16 DSPs** plus board SDRAM
   contention. *Deferred; not expected to be needed* once the hard optimisation
   phase runs. Would move Model 3 from pure-FPGA to hybrid (like Dreamcast's
   earlier headless AICA phase). Last resort only.

---

## 9. Milestones

| Milestone | Scope | Gate / exit criterion |
| --- | --- | --- |
| **M1: PPC 603e + FP64 FPU** | Original scalar in-order PPC 603e core, MMU/BAT, 16K/16K caches, sequenced IEEE FP64 FPU (`fres`/`frsqrte`). | Verilator lockstep vs QEMU `603e` passes; **out-of-context Quartus Pro 26.3 fit on `A5EB013BB23BE4SCS` ≤ ~9,000 ALMs at 66 MHz.** (First go/no-go gate.) |
| **M2: Real3D Renderer (sim)** | Culling tree traversal, matrix stack, T&L, lighting/fog/trilinear/microtex/checkerboard rasteriser + LOS readback against our own synthetic test scenes. | Framebuffer output matches Supermodel reference renders on synthetic scenes; bandwidth/cycle counts measured. |
| **M3: System integration (sim)** | MPC105, Step 1.0 memory map, Tilegen, 53C810 SCRIPTS DMA (incl. VF3 single-step quirk), JTAG, RTC, i8251, 315-5649. | Synthetic boot test passes; user-supplied local `vf3` ROM boots to attract in simulation (no ROMs committed). |
| **M4: DE25 whole-machine fit** | DE25 shell + Bank B/SDRAM arbiters + ROM staging + scanout + timing closure at 66/100 MHz. | Quartus Pro 26.3 fit closes timing inside 46,800 ALMs / 358 M20Ks / 188 DSPs without relaxing constraints. |
| **M5: Sound** | `fx68k` + time-multiplexed dual SCSP (`getbass` / KL5C80A16 deferred). | Audio output validated; whole-machine re-fit closes timing. |

*(Add `fes/core.toml`, `fes/core.mk`, and `.github/workflows/fes-core-ci.yml`
in M1 once the first core, recipe, and simulation exist, per
`docs/native-core-repos.md` in `fes-system/fes`.)*

---

## 10. Open Questions for Deano

1. **Pure-FPGA vs hybrid sound:** if M4 misses 46,800 ALMs by a few thousand,
   is running the 68EC000 + 2× SCSP sound board on the Cortex-A76 acceptable as
   a fallback, or should we hold the pure-FPGA line (even if it means dropping
   to a larger future board)?
2. **Display refresh (57.52 Hz vs 60 Hz):** is 57.52-in-60 Hz frame-repeat
   judder acceptable for the first kit milestone, or do we want a 57.52 Hz
   HDMI mode planned upfront?
3. **ROM loading path:** should Model 3 piggyback on the HPS→Bank B loader
   design being built for Dreamcast production (rather than inventing a second
   ~107 MiB uploader)?
4. **`getbass` scope:** include the KL5C80A16 fishing-rod I/O CPU in Step 1.0
   fabric, or defer `getbass` until `vf3`/`vf3tb` run on a kit?
5. **M1 CPU start:** start a fresh from-scratch PPC 603e in `cores/fes-model3`
   targeting 66 MHz scalar, and commit to the ≤ ~9,000-ALM OOC gate before
   starting Real3D RTL?

---

## 11. Decisions (24 December 2026)

1. **Sound fallback to HPS:** deferred; not expected to be needed once the hard optimisation phase runs.
2. **Display refresh:** 57.52 Hz content judder on the fixed 720p60 output is accepted for the first milestone.
3. **ROM loading:** evaluate when we get there, after recent improvements on `fes` main.
4. **`getbass` / KL5C80A16:** deferred.
5. **M1 CPU start:** approved — start a from-scratch, reusable, standalone PowerPC 603e (integer core first).
