# Sega Model 3 Step 1.0 Mainboard System Core (`model3_sys`)

Clean-room full mainboard integration (Milestone M3b) combining:

- `ppc603e` (M1): PowerPC 603e integer + IEEE FP64 FPU + MMU + L1 caches (`150.0 MHz` `ppc_clk` on DE25; `step15` selects `PVR=0x00060103` and default `HID1=0xC000_0000`)
- `m3_ppc_bridge.sv`: Self-aligning synchronous `3:2` (`150.0 MHz` `ppc_clk` ↔ `100.0 MHz` `clk`) FF-to-FF bridge with 0 combinational LUTs across the `3.333 ns` cross-domain edge pair, 0 false paths, four 64-bit beats per instruction or data line, `snoop_inv_*`, `int_n`, `step15`, `line_tick`, and 4-bit delta-accumulated telemetry counters
- `r3d_top` (M2): Real3D Mercury Step 1.0 / Step 1.5 renderer
- `m3_periph_top` (M3a): Tilegen + compositor, NCR 53C810A SCRIPTS DMA, Real3D
  DMA (`0xC200_0000`), MPC105/MPC106 PCI bridge, 10-device Step 1.x / 17-device
  Step 2.x JTAG chain, `315-5881` security board (`0xF01A_0000`, disabled when
  `sec_key == 0`), `315-5649` I/O + `93C46` EEPROM, RTC-72421, i8251 MIDI
  USART, and system/IRQ registers
- `m3_r3d_host.sv`: Real3D status/LOS registers (`0x8400_0000`), command port
  flush (`0x8800_0000`), 512-entry M20K VROM/Poly-RAM texture upload queue (`0x9000_0000`,
  auto-drained on VBlank or when full;
  2-word packet mode on Step 1.0, 3-word direct headerless mode on Step 1.5 routing
  addresses `< 0x10_0000` to `poly_ram` and `>= 0x10_0000` to `vrom`),
  CPU Texture FIFO writer & packet drainer (`0x9400_0000` -> `r3d_mem` region 4
  via dedicated `txup_src_fifo` select), ordered `cull_lo`/`cull_hi`/`poly_ram`
  bus update log (`0x8C00_0000`/`0x8E00_0000`/`0x9800_0000` -> `r3d_mem` region 5),
  config regs (`0x9C00_0000`), and ping-pong / draw-frame / VBlank synchronization
- `m3_bus.sv`: Rotating anti-starvation arbiter across PPC D-bus, PPC I-fetch,
  and NCR 53C810A DMA; fast 64-bit BE `sys_mem` path (Main RAM, Fixed CROM,
  16×8 MiB Banked CROM, Backup RAM, and 128 KiB `315-5881` Security RAM at
  `0xF018_0000..0xF019_FFFF` / `0xFE18_0000` mapped to Bank B `0x0102_0000`);
  64->32->8 splitter and byte-address-invariant
  BE<->LE bridge (with mandatory 1-cycle wait state on `0xF8FF_F000` MPC105
  direct writes and registered-ack masking in `ST_IDLE`). A main RAM store
  retires from the PPC data port when the bus captures its payload. The bus
  holds that payload until the memory grant and can accept the next request
  on the same edge. Reads and DMA keep their registered responses.
- `model3_sys.sv`: Top-level wiring, timebase/RTC/line-tick dividers,
  `r3d_mem` (3-client) / `tg_vram` (2-client) / `tg_pal` (2-client) arbiters,
  zero-multiplier scanline compositor pipeline, and 496×384 RGB888 video output

All RTL and simulation code is original and licensed under `GPL-3.0-or-later`.
No ROM data is included.

## System memory reads

Bank B returns the complete aligned 32-byte line on every read, most
significant word first. It holds the response through writes and until
the next system read completes. On an aligned instruction refill the
bridge captures the first pair of words on the Bank B acknowledgement
edge and the remaining three pairs on successive machine clocks.
The machine request finishes after the fourth pair. Another master can
then use the bus while the CPU drains the last words. IBUS counts
machine request cycles and excludes those local tail cycles.

The bridge accepts each pair on a non-duplicate phase. With an empty
queue the CPU consumes the high word directly and buffers the low word.
Otherwise it consumes the oldest buffered word and appends the pair.
At 3:2 the queue holds at most three words. The CPU receives all eight
words on consecutive edges even when a redirect or invalidation causes
the cache to discard the result. Scalar fetches and peripheral accesses
keep their word replies. On a data refill the CPU can request any of
the four beats first and the bus wraps within the line.

While a read-ahead burst continues, a new access can use indices
outside the remaining range. A partial write invalidates its index even
when another index fills on the same clock. A later miss waits for the
active burst to finish. Peripheral transactions share one registered
little-endian payload and keep it stable until completion. The bus
assembles both halves of a read in one register. Only the acknowledged
master consumes a read result. A fixed CROM hit can return directly
from the held line at the same time.

## Real3D memory ordering

The three requesters (`host_fifo`, `geom`, and `txup`) hold their payload
through acknowledgement. The arbiter grants on the request edge, holds the
owner across stalls and rotates after each completed transfer. The port
addresses 32-bit words. Low culling RAM (`0x8C00_0000`), high culling RAM
(`0x8E00_0000`), and polygon RAM (`0x9800_0000`) all enter through the host,
which routes them through the ordered update log whenever a render is active,
pending, or buffered updates remain. Most regions use the low word and four
byte enables. Region 5 transfers one update log entry at an even word address.
The low word contains the destination, region and byte enables. The high word
holds the data.

A culling or polygon write can release the CPU when the host latches
its private copy. Later accesses and render starts wait for the pending
write. Bank B accepts a posted write on FIFO insertion and tracks it
until the AXI B response. The log has its own counter so log writes
do not fence reads of unrelated geometry. Only a matching line
invalidates cached geometry.

The host keeps the update log in a 2 MiB ring. A command flush and a
Tilegen draw together mark the end of a scene. After a ping-pong flip
this takes effect at VBlank. If another frame is still rendering, the
host keeps logging new writes. When the renderer is free, the host
replays only through the most recent complete submission. The next
upload can already contain a new list pointer without its objects.
Those writes stay in the ring until the submitted scene is safe from
changes. A read waits for all earlier writes to reach live memory.

The host captures Mercury modeword bit 2 and the four Tilegen plane
priorities at the same submission boundary. A pending scene keeps both
while memory drains. A newer complete submission replaces them together.
A blocked submission produces a white 3D surface. Tilegen can still draw
the foreground.
Changing the mode alone cannot uncover the previous surface. See
`CReal3D::DrawFrame` in Supermodel's `Src/Model3/Real3D.cpp` and the
synthetic JTAG sequence in `sim/de25/tb_m3_de25.cpp`.

The write FIFO retains the payload until issue. Its synchronous RAM
outputs drive AXI W, including when W and AW stall independently.
Separate rows hold zero, the clear colour and the loader word. A
loader write waits one cycle for its row before issue.

## Tilegen pattern changes during scanout

A Tilegen draw and an external scan can occur in either order. The
DE25 snapshots the scroll and name tables at scan start. A pattern
under an old name can still change while Tilegen reads the image.

After a draw, the first pattern store in active video closes the
window for new scans. If a scan is already reading rows, the store
waits before bus arbitration until that scan finishes. This leaves
the port free for the remaining rows. A transfer that owns the port
keeps it through acknowledgement. The next draw reopens the window.
An upload can cross a vertical blank. With no further draw the hold
on starting a scan expires at the second blank. An unfinished scan
still protects a deferred store until its last pixel, even across a
draw or several blanks.

A pending scan that has waited through two blanks gets the next
eligible window even if the guest writes continuously after each
draw. The external display can keep two scan requests pending.
Further requests coalesce until a scan starts. Each scan takes the
surface available when it starts. The request queue stores no
images. The guest raster and the standalone scan mode are unchanged.

The guard covers pattern words below `0x3D800` in Tilegen VRAM.
A palette write, a name table update or software streaming tiles
without issuing draws cannot start a hold.

## Clocking and raster timing

On DE25-Nano, a single 3-output IOPLL (`boards/de25nano/model3/machine_pll.ip`,
registered in `boards/de25nano/model3/model_clocks.py`, `1500 MHz` VCO from
`CLOCK1_50`) produces `100.0 MHz` `machine_clk`, `12.295082 MHz`
`machine_audio_clk`, and `150.0 MHz` `ppc_clk`. `u_cpu` runs on `ppc_clk`.
`m3_ppc_bridge.sv` connects it synchronously to the 100 MHz system bus
with no `set_false_path` or clock-group cuts.

`m3_timing` advances Tilegen once per 4,100 machine clocks on DE25.
Both steppings have 424 lines per frame (17.384 ms, 57.52 Hz). With
the ping-pong line programmed to 239, Tilegen emits the flip pulse
144 lines (5.904 ms) before the VBlank interrupt at active line 383.
Real3D can defer work if the previous frame is still busy.
The line divider runs entirely in the machine domain. CPU stalls,
power saving and changes in instruction mix cannot move those deadlines.
Software can still miss a deadline, and the 60 Hz display can repeat a scene.
Check the draw, render and scanout counters to measure fresh frames.

The PowerPC timebase and decrementer run at a quarter of the 66 MHz
guest bus clock in both modes. `m3_ppc_timebase` generates 11 enables
per 100 CPU clocks on DE25, giving 16.5 MHz or 286,836 ticks in a
nominal frame. The fractional count persists across scanlines and
frames. Time also advances through memory stalls, power saving and
render overruns. The VF3 arcade experiment in `trzy/model3` reads TBL at
frame flips in `experiments/vf3/src/patch_flush.S`. Successive flip
timestamps in `experiments/vf3/results/flush/results.txt` differ by
286,831 and 286,844 ticks on that Step 1.0 board.

## Simulation

```sh
cd cores/fes-model3/sim/sys
make test
```

Runs Verilator `--lint-only -Wall` across the full system (0 warnings) and
executes `tb_model3_sys.cpp` (clean-room synthetic PPC 603e boot ROM testing all
mainboard subsystems end-to-end, including 53C810A DMA, external interrupts,
Real3D texture uploads + triangle render + LOS, Tilegen 2D foreground/background
compositing, and 496×384 frame capture).

`test-native-pace` checks every line strobe and timebase pulse at the
DE25 clock ratio, including independent reset release. `test-raster`
reads TBL from a synthetic interrupt handler in both CPU modes. It checks
DEC and VBlank wakeups and the Tilegen blank level under varying memory
stalls, including a full frame with no instructions retired.

`test-tile-update` checks the pattern boundary, waits across blank,
reset during an upload and progress under continuous writes.
`test-scan-request` compares pending requests against a count with
simultaneous arrivals and starts in both scan modes.

Optional local-only ROM-zip smoke mode (not invoked by `make test`):

```sh
./build/sys/Vmodel3_sys --vf3-zip /path/to/vf3.zip --cycles 8000000 --ppm out.ppm
```

Out-of-context Agilex 5 fit results live in
[`cores/fes-model3/fit/sys/RESULTS.md`](../../fit/sys/RESULTS.md).
