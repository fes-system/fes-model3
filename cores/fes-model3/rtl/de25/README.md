# DE25-Nano Platform Shell (`m3_de25_system`)

Clean-room Sega Model 3 Step 1.0 platform shell targeting the Terasic DE25-Nano (`A5EB013BB23BE4SCS`).

Uses FES's shared CPU-based HDMI system (`de25-video-tiers.md` Option 2 / `cpu-hdmi-capture-path.md`): the FPGA emits raw `FVC1` (`BGRX8888`) `496×384` frames into the 3×2 MiB HPS DDR capture window via a 128-bit Avalon-MM write master (`fes_de25_hps_window_capture` -> `F2SDRAM` -> `CpuHdmiWorker` -> `fes_de25_min_scanout` -> ADV7513). This keeps 100% of LPDDR4 Bank B bandwidth available for Model 3 compute/rendering, avoids custom FPGA HDMI scanout/CDC logic, and enables Cortex-A76 NEON scaling, CRT effects, Tenfoot overlays, and FogCast network streaming.

## Modules

- `m3_bankb_axi.sv`: Unified 256-bit AXI4 bridge & arbiter targeting FPGA LPDDR4 Bank B (29-bit address window zero-extended to the 30-bit EMIF address). Serves all 9 `model3_sys` memory ports with rotating round-robin arbitration, BE64↔LE64 swapping on `sys_mem`, guest ROM write protection, a 32-byte system read buffer, a 16 KiB geometry and upload read cache, a write-through depth/stencil cache holding 64 tiles, and the host loader. Scanout uses 128-pixel bursts and Tilegen uses a 32 KiB direct-mapped VRAM cache. Both can return hits while DDR serves another client. Posted VRAM writes invalidate their line. Reset and loader writes trigger a 1,024-cycle tag scrub before guest VRAM reads resume.
- `m3_fvc1_capture.sv`: Synchronous 100 MHz `FVC1` (`BGRX8888`) raw-frame DDR capture writer (`496×384`, 3×2 MiB slots at word offset `0x000A_0000` / byte `0x00A0_0000`, stride `200` 128-bit words = `3,200` B/row, 4 KiB burst boundary splitting, `TRAILER+3` stripe watermark every 16 lines, slot-0 `TRAILER+4` `"RAST"` beacon).
- `m3_de25_loader.sv`: 32-bit Avalon-MM host loader, hardware zero-clear FSM (`CLR!` over Main RAM + GFX RAM while preserving ROMs and Backup RAM), board input/EEPROM registers, and live telemetry.
- `m3_de25_system.sv`: Top-level wrapper (100 MHz machine, 150 MHz CPU) integrating `model3_sys`, `m3_bankb_axi`, `m3_fvc1_capture`, and `m3_de25_loader`.

## LPDDR4 Bank B Memory Map

| Base | Size | Region | Guest Access |
| --- | --- | --- | --- |
| `0x0000_0000` | 8 MiB | Main RAM (`sys_mem` reg 0) | R/W (BE64↔LE64) |
| `0x0080_0000` | 8 MiB | Fixed CROM (`sys_mem` reg 1) | R/O |
| `0x0100_0000` | 128 KiB | Backup RAM (`sys_mem` reg 3) | R/W (BE64↔LE64) |
| `0x0102_0000` | 128 KiB | `315-5881` Security RAM (`sys_mem` reg 3, `0xF018_0000` / `0xFE18_0000`) | R/W (BE64↔LE64) |
| `0x0140_0000` | 1 MiB | Tilegen VRAM (`tg_vram`) | R/W |
| `0x0150_0000` | 128 KiB | Tilegen Palette (`tg_pal`) | R/W |
| `0x0180_0000` | 2 MiB | Real3D depth/stencil, 16×8 tiles, 4 bytes per pixel | R/W |
| `0x01C0_0000` | 4 MiB | Real3D colour, four linear 1 MiB slots | R/W |
| `0x0200_0000` | 4 MiB | Real3D `cull_lo` (`r3d_mem` reg 0) | R/W |
| `0x0240_0000` | 1 MiB | Real3D `cull_hi` (`r3d_mem` reg 1) | R/W |
| `0x0280_0000` | 4 MiB | Real3D `poly_ram` (`r3d_mem` reg 2) | R/W |
| `0x02C0_0000` | 1 MiB | Real3D `tex_fifo` (`r3d_mem` reg 4) | R/W |
| `0x02E0_0000` | 2 MiB | Real3D update log (`r3d_mem` reg 5) | Private |
| `0x0300_0000` | 8 MiB | Real3D texture RAM, 16×16 tiles, 2 bytes per texel | R/W |
| `0x0380_0000` | 1 MiB | Real3D triangle overflow, 8,192 records | None |
| `0x0400_0000` | 32 MiB | Real3D VROM low (`r3d_mem` reg 3, `r3d_mem_addr[23] == 0`) | R/O |
| `0x0600_0000` | 2 MiB | Master and slave SCSP RAM | R/W |
| `0x0620_0000` | 512 KiB | Main sound program | R/O |
| `0x0628_0000` | 128 KiB | DSB2 program | R/O |
| `0x062A_0000` | 128 KiB | DSB2 work RAM | R/W |
| `0x0700_0000` | 16 MiB | SCSP sample ROM | R/O |
| `0x0800_0000` | 128 MiB | Banked CROM (`sys_mem` reg 2) | R/O |
| `0x1000_0000` | 32 MiB | Real3D VROM high (`r3d_mem` reg 3, `r3d_mem_addr[23] == 1 && cfg_vrom64`; wraps to `0x0400_0000` when `!cfg_vrom64`) | R/O |
| `0x1200_0000` | 32 MiB | DSB2 compressed audio, two 16 MiB banks | R/O |

The triangle ring uses four full-width 256-bit beats per record and its own posted write count. An external read is eligible only after every selected record has received its write responses. Single-record reads handle unaligned starts and short tails. Four-record reads always start on a 512-byte boundary. A guest reset still drains accepted AXI reads and discards any remaining triangle data. Sound keeps strict read priority.

Depth/stencil and texture tiles both fit in one aligned 512-byte AXI burst. Tiles are stored left to right, then top to bottom, as are the pixels within each tile. There are 31 depth tiles per row and 128 texture tiles per row. The guest and renderer continue to issue linear writes. A raw Bank B dump sees the tiled order. All four colour slots have separate on-chip checkerboard marks, so a depth clear preserves already rendered translucent layers.

A depth word in a raw dump stores the line-of-sight bit (stencil bit 7) in bit 31 and the FP32 depth magnitude in bits 30 to 0. Depth testing rejects negative values other than minus zero. The multiplier flushes subnormals, so magnitude code 1 represents minus zero. The bridge restores the original depth and stencil on reads. The surface occupies the first 761,856 bytes of the reserved window. A full clear takes 1,488 bursts.

A depth-only hit uses one synchronous RAM read even when the AXI read channel is busy. Consecutive depth requests can use any lane of the same word, including checkerboard pixels two lanes apart during a refill. A hit must be behind the fill position or outside the sets the burst can still change. A conflicting store blocks this reuse. Separate tag lookup ports allow a previous pixel to update the cached depth while the next pixel is tested. The bridge serialises accesses to the updated word and read/write collisions on the same RAM beat. It waits for posted writes before refilling a tile.

The posted write FIFO can issue one address/data pair per clock when both channels are ready. The registered head only advances when both halves of the previous write have transferred. An outstanding-response slot is reserved before each issue. Each grant uses a mask starting after the previous writer, wrapping to client zero if needed. The system bus and Real3D host can release a writable store at FIFO admission. PowerPC refill hits use the 32-byte system buffer even during an unrelated AXI read burst.

Scene updates alternate a 64-bit log read with a destination store. Adjacent full-word stores to one 32-byte beat share one posted slot and one B response. The last full write to a lane wins. An intervening partial store closes the group and keeps its own byte mask. A gap in requests, a read outside the log, a fence, a full beat or a 16-clock age limit also closes the group. Geometry cache invalidation still runs on each store. A miss in destination RAM waits for all the posted destination writes to complete.

A stream of single-beat stores can keep external memory serving writes
while an accepted read is still waiting for its data. After 128 clocks
waiting for a read address to be accepted or a read beat to arrive,
Bank B pauses new issues from the posted write FIFO for up to 384 clocks.
The pause gives the controller time to drain outstanding writes and
select a read. Read data or an idle read channel resets the counter.
It wraps to let writes through even if a read stalls indefinitely.
Neither half of an issued write is withdrawn. The bound is on the
pause in new writes. The external read latency can be longer.

The Tilegen pattern cache holds 1,024 lines of 32 bytes. Equal offsets in different 32 KiB pages often appear in the same scanline. XOR the five page bits into both halves of the ten-bit set index so those reads can share the cache. Retain all five page bits in the tag. A fill indexes by the outstanding DDR address. A lookup or a posted CPU write uses the live VRAM address. The DDR byte address, the name and row snapshot and the CPU write fence are unchanged.

The read engine can have three ordered transactions in flight on ID zero. It holds the active response, an accepted address, and a final request in the address registers. A stalled AR retains its address and burst length across earlier RLAST handovers. Each pending request reserves its owner and retains the return lane. A sample miss has first choice of the next slot, followed by system, depth, texture and geometry demand. Scanout and Tilegen requests stop further graphics lookahead after the first handover. After seven handovers the engine drains any remaining requests before normal arbitration resumes. Loader transfers stay exclusive.

A depth miss can follow a scan burst because its return lane comes from the tiled depth address. The bridge reserves both depth tiles for an aligned pair and holds conflicting writes until the data arrives. Clean tiles still allocate locally. When no demand wins the address channel, the tag pipeline can predict the next texture miss. The bridge checks the tile against the held request before forwarding data. If the hint expires or is cancelled, the bridge drains the response through RLAST without acknowledging any row.

A read near the end of a polygon or VROM cache line can start an idle 512-byte fetch of the next line. The hint stops at a 4 MiB boundary. Update log replay looks ahead from the fifth beat of each line and stops at the 2 MiB limit. Writes to separate cull and polygon addresses can continue during a log fill. The destination write can also fetch the next four entries from a resident line. A competing write invalidates a speculative fill even on its last beat.

After the first depth clear, the write engine can clear the unused colour slot between foreground writes. It excludes the scan slot, the render slot and all completed images waiting for display. Each issued burst finishes both AXI channels, even if a new frame starts. The next frame can reuse this clear only for a full-surface transparent fill of the prepared slot, after all 1,488 bursts and their write responses have drained. A partial preparation still requires the regular clear. The first 13 data beats of each full colour clear burst also clear the corresponding 13 ten-bit words of checkerboard marks.

Fog fills use the same burst addresses. The colour writer counts 62 accepted beats per scanline across burst boundaries and enables only lanes inside the requested rectangle. A partial fill preserves checkerboard marks. The rasterizer issues it only over a uniform region whose marks the frame clear has already reset.

## Avalon-MM Host Map (`host_address[29:0]`)

- `host_address[29:28] == 2'b00`: 256 MiB Bank B low aperture `0x0000_0000..0x0FFF_FFFF` (R/W while `!running && !clear_active`; R/O while `running`).
- `host_address[29:28] == 2'b01`: Register page (`0x00` ID `"M3L1"`, `0x04` STATUS, `0x08` CMD `"RUN!"`/`"STOP"`/`"CLR!"`, `0x0C` CLEAR_STATUS, `0x10` CAP_INFO, `0x14` CAP_SEQ, `0x18..0x30` telemetry, `0x34..0x3C` I/O, `0x40..0x44` 93C46 EEPROM, `0x48` CAP_DROPPED, `0xA8` `CFG`: bit 0 `step15`, bit 1 `step20`, bit 2 `step21`, bit 3 `cfg_vrom64`, bit 4 `cfg_ski`, bit 5 `cfg_dsb2`, bit 6 `cfg_dsb2_32m`, `0xAC` `SEC_KEY`: 32-bit `315-5881` encryption key, both writable while `!running`). Note: `EEP_CTRL`/`EEP_DATA` operates when `running == 1` (outside `guest_rst`).
- `host_address[29:28] == 2'b10`: Upper 32 MiB Real3D VROM staging window `0x2000_0000..0x21FF_FFFF` mapped to physical Bank B `0x1000_0000..0x11FF_FFFF` (`ldr_addr[28] = host_address[29]`). Tilegen palette snooping is guarded with `!ldr_addr[28]` so upper-VROM uploads never alias onto Tilegen palette RAM.

### Optional DSB1 / DSB2 audio

The default configuration leaves the digital sound board reset and passes
the existing sound port and audio through unchanged. Setting `CFG` bit 5
enables the board; combining it with `CFG` bit 0 (`step15`) selects DSB1
mode (shared `fes_z80_fast` Z80 for *Scud Race*, ports `E0..E9` and
`F0/F1`, always reading MPEG bank 0). Clearing `CFG` bit 0 selects DSB2
mode (second shared `m68000` for *Sega Rally 2*, *Daytona USA 2*,
*Spikeout*, and *Star Wars Trilogy*). Both modes share the same MIDI FIFO,
Bank B regions (`0x0628_0000` program ROM, `0x062A_0000` work RAM,
`0x1200_0000..0x13FF_FFFF` MPEG ROM), `cdi_fmv_mp2` decoder, resampler,
and SCSP mixer.

The Step 2.1 bit alone does not enable it. Loading a game through the
current FES catalog still uses the main sound board alone for DSB1 until
the matching `fes` loader update lands. The following interface is for
bring-up.

1. With the guest stopped, set `CFG` bit 5, plus bit 6 for a second 16 MiB
   bank. Set these before `CLR!` so the clear includes DSB2 work RAM.
2. Stage the 68000 program at `0x0628_0000` with each big-endian word
   stored low byte first, like the main sound program. Stage raw Layer II
   bytes in file order at host addresses `0x2200_0000..0x23FF_FFFF`.
   The high window translates those to Bank B `0x1200_0000..0x13FF_FFFF`.
3. Start the guest as usual. The two sound CPUs execute independently.
   Only one transaction owns the sound port at a time. The DSB2 CPU and
   decoder take idle slots between main sound requests.

The board mirrors accepted mainboard MIDI bytes into a 32-byte receive
queue. The model implements the receive side of the UART, level 1 receive
and 1 kHz level 2 timer interrupts, and the low byte of the MPEG control
port. It covers play, stop, loop start, channel selection and stereo gain.
It does not model UART transmission or separate front and rear speakers.
The 11 MHz CPU rate follows the estimate in Supermodel `CDSB2::RunFrame`.
See [Supermodel DSB.cpp](https://github.com/trzy/Supermodel/blob/master/Src/Model3/DSB.cpp)
for `WriteMPEGFIFO` and [MAME dsb2.cpp](https://github.com/mamedev/mame/blob/master/src/mame/sega/dsb2.cpp)
for `dsb2_map` and `system_control_w`. The bank bit comes from inverted
system control bit 3 and is latched at play on a two-bank board.

The [CD-i Layer II decoder and test model](https://github.com/fes-system/fes-cdi/tree/626f3f080672b8403b3f517f768b2e041e139f41/cores/fes-cdi)
are GPL-3.0-or-later. The Model 3 copy maps the small tables into separate
memories and uses serial field extraction, degrouping and rounding. Both CPUs use the shared `m68000` selected by `fes/core.toml`.
The chip runs both the decoder and the stereo mixer. HDMI and the PCM2 ring
sample the same output.

The sound suite compares generated Layer II streams with the integer model
and boots an original DSB2 program against a stalling sound port. The DE25
`+dsb2` case sends commands from a synthetic PowerPC program and checks
the returned work RAM values, main sound MIDI count and captured stereo PCM.
Neither test needs game data.

## Display timing

At 100 MHz the guest takes at least 4,100 × 424 clocks per frame, or
57.52 Hz at full speed. VBlank and Real3D submissions follow the guest
raster. The [PowerPC timebase](../sys/README.md#clocking-and-raster-timing)
runs independently at 16.5 MHz. Each 60 Hz output raster opens a window at line
352. If a completed image is eligible the DE25 requests a scan right
away. Otherwise it waits for an eligible image until line 512, then
requests a scan even for a repeat. The window gives the guest another
3.56 ms to finish a frame without missing a full output raster. The
deadline is 5.29 ms before the next top of frame. The standard shell
supplies both line markers even when no monitor is attached.

VF3 can submit new geometry before the corresponding sky changes. The
DE25 waits for two starts of active guest video after a Real3D command
flush. Rendering time counts toward the wait. If the guest has not
submitted the next scene by the second start, the background can still
belong to the previous camera. In that case the compositor waits for
the third start. A late submission in the middle of the field cannot
release the image early. A final draw can still reach the display when
submissions stop. The wait adds presentation latency but leaves the
renderer and guest timer running.

The compositor keeps its slot until a later scan takes a completed image.
It takes the oldest eligible image or repeats the current one. An image
that finishes on the scan start clock can be shown immediately if it is
eligible and no older image is waiting. With a draw in progress there
is room for two completed images. The third can stay queued until the
next draw needs a slot. If none has been shown by then the oldest is
recycled. A late scan finishes before the next one starts.

The four Tilegen plane priority bits travel with each submitted scene.
A later priority write cannot put an older picture back in front of
the tiles while its replacement is still drawing or waiting for a scan.
When no draw is pending or queued, a tile-only change can still take
effect on a new scan after the next guest field begins. Before the
first scene, each scan uses the current priority.

On DE25 a request in the last eight active lines or in vertical blank
waits until the next active line zero. At scan start Tilegen latches the
layer controls, selected priority and colour offsets. Bank B takes a copy of the
last 40 KiB of Tilegen VRAM, including the scroll, mask and name tables.
Each of the 80 bursts takes one scanout arbitration turn. Earlier VRAM
writes drain before the first burst. Writes to that range wait until
the copy finishes. CPU reads use live data. The scan uses the copy only
for that range, so palettes and pattern data outside it remain live.
The [system arbiter](../sys/README.md#tilegen-pattern-changes-during-scanout)
keeps an active-field pattern upload after a draw from changing tiles
partway through an external scan.
The standalone system bench uses the guest raster without the shell.

The `test-de25` bench waits for the captured frame's 96th row
watermark before prompting a PowerPC pattern replacement. In both
display phases it checks every row of a single column in the current
frame and the next, including the rows after the write request.

Each Tilegen row page has an 8-bit generation. The compositor treats
a different tag as transparent. A page is cleared on first use and
before a generation repeats. VRAM requests stay stable until a reply.
A waiting CPU or DMA access gets the next grant between pattern words.

## Frame counters

The loader exposes two wrapping 16-bit counters at offset `0x74`. The low half counts Real3D frame completions (`RENDER`). The high half counts scans that select a previously unshown 3D image (`FRESH`). A queued image can count even if no render finished during the preceding scan interval. An eligible render completing on the start clock can also count. A repeated 3D layer can still contain new Tilegen pixels. Use the separate FVC1 sequence (`SEQ`) to measure completed composite captures. None of these counters measures physical HDMI output.

The compositor scans one row while Tilegen fills the next. If a row takes longer than its budget the scanner waits for it, so a slow producer cannot overwrite a row still being scanned.

`m3_kit_loader watch` samples the following registers every 250 ms. Divide differences by the actual elapsed time between the first and last samples. Take differences modulo the counter width. A frame count alone cannot show whether two successive images were different.

| Offset | Fields | Meaning |
|---|---|---|
| 0x78 | VSYNC (22 bits) | Frame number from the last synchronized HDMI raster beacon. Continues during guest reset. |
| 0x7C | DRAW (high 16), VBL (low 16) | Tilegen draw requests and guest VBlank entries. The initial blank level at reset is excluded. |
| 0x80, 0x84 | IC_HIT, IC_MISS | PPC instruction cache lookups, including speculative fetches. |
| 0x88, 0x8C | DC_HIT, DC_MISS | PPC data cache lookups. |
| 0x90, 0x94 | IBUS, DBUS | Machine clocks with an instruction or data memory request asserted, including the acknowledgement clock. The two ports can overlap. |
| 0x98 | R3D_CLK | Machine clocks spent rendering a frame, excluding standalone texture upload. |
| 0xE0, 0xE4 | LSU_WAIT, FPU_WAIT | PPC clocks stalled for memory or floating point. |
| 0xE8 | IF_WAIT | PPC clocks with a live unanswered instruction request, both fetch buffers empty and decode free to advance. |
| 0xEC | IF_LSU | Same unanswered fetch condition during LSU_WAIT instead of free decode. |
| 0xF0 | IF_KILL | Demand words of instruction line fills discarded on return due to a current or earlier redirect. |

The performance counters at 0x80 through 0x98 and 0xE0 through 0xF0 are 32 bits wide. These and the two Tilegen counters clear with RENDER and FRESH. The raster beacon counts refreshes of the output timing generator. Use CPU-HDMI worker status to check the number of composites actually presented, skipped frames, slot races and underflows. Physical signal integrity is outside these measurements.

IF_WAIT and IF_LSU exclude killed requests and redirect edges. A stalled
decode for another reason counts in neither. LSU_WAIT minus IF_LSU gives
memory stalls without this fetch overlap. These are observations of pipeline
state, not a prediction of cycles saved. IF_KILL counts responses, including
ones that still populate the cache. It excludes hits, bypass reads, cancelled
tag lookups and successors served from the tail of a fill.

The three fetch events are registered one PPC cycle before the bridge counts
them. Read differences over a window with unsigned 32-bit subtraction. Reads
of separate registers are not atomic.
