# FES PowerPC 603e

A from-scratch, reusable 32-bit PowerPC 603e core written for FES. It contains
no RTL or microcode from another core.

Includes the integer pipeline, IEEE-754 double-precision FPU, 603e MMU (BATs +
64-entry 2-way software-loaded ITLB/DTLB), 16 KiB 4-way VIPT instruction and
data caches, and the MPC603EUM Table 4-1 exception model. It has passed full
simulation on Verilator 5.032 and 5.054, is integrated into `model3_sys` and
running Step 1.0 titles on DE25 hardware, and closed a **150.0 MHz**
out-of-context Quartus Pro 26.3 fit across all four Agilex 5 corners
(`A5EB013BB23BE4SCS`).

## Using it

`ppc603e.sv` is the top level.

- **Parameters.**
  - `PVR_VAL` sets the read-only Processor Version Register when `step15=0`
    (default `32'h0007_1202`, the MPC603r / "Goldeneye" 2.1 PVR that Supermodel
    supplies for Model 3 Step 1.0).
  - `STEP15_PVR_VAL` sets the read-only PVR when `step15=1` (default
    `32'h0006_0103`, the MPC603e / "Stretch" 1.3 PVR for Model 3 Step 1.5).
  - `step15` input port selects `STEP15_PVR_VAL` (`1`) or `PVR_VAL` (`0`).
  - `FOLD_SINGLE` defaults to 0 for the 150 MHz CPU target. The Model 3
    system folds single-precision multiply issue into acceptance only when
    `ppc_clk` is at most 100 MHz. DE25 uses 0 in both modes. Within
    the CPU, `step15` controls only the PVR.
  - `CI_EN`, `CI_BASE`, `CI_MASK` (default `0`, `0`, `0`) define an optional
    physical address window forced cache-inhibited (`(pa & CI_MASK) == CI_BASE`
    when `CI_EN=1`), bypassing both caches and raising alignment (`0x0600`) on
    `dcbz` even when translation is off.
- **Clock, reset, and interrupts.** Single rising-edge `clk`, synchronous
  active-high `rst`. Each `tb_tick` advances the 64-bit timebase
  (`TBL`/`TBU`) and decrementer (`DEC`) at one quarter of the guest bus
  frequency. External (`int_n`) and system management (`smi_n`) requests
  are active-low levels. Machine check (`mcp_n`) and soft reset
  (`sreset_n`) latch on falling edges. `HID0[EMCP]` enables the machine
  check input. A machine check with `MSR[ME]=0` enters `checkstop`
  until reset.
  A pending enabled interrupt holds younger instructions in decode
  while older work drains. If EX is then empty, it admits the next
  instruction to provide the precise resume PC. This also handles a
  fully cached loop with no natural gaps in retirement.
- **Instruction port.** 32-bit word-aligned (`i_req`, `i_addr[31:2]`, `i_ack`,
  `i_rdata[31:0]`). `i_req` and `i_addr` stay stable until `i_ack`. Any number
  of wait cycles is allowed. If a branch, `rfi`, or exception redirects while a
  fetch is in flight, the core keeps `i_req` and `i_addr` stable until `i_ack`,
  discards that word, and then issues the redirected fetch.
- **Data port.** 64-bit big-endian (`d_req`, `d_we`, `d_addr[31:3]`, `d_be[7:0]`,
  `d_wdata[63:0]`, `d_ack`, `d_rdata[63:0]`). Byte offset 0 maps to `d_be[7]` and
  bits `[63:56]`; byte offset 7 maps to `d_be[0]` and bits `[7:0]`.
- **Trace and cache stats.** `dbg_retire`, `dbg_pc[31:0]`, and `dbg_inst[31:0]`
  pulse for one cycle on each retired instruction (not on faulting
  instructions). `dbg_ic_hit`, `dbg_ic_miss`, `dbg_dc_hit`, and `dbg_dc_miss`
  pulse for one cycle on each cache lookup outcome. The registered
  `dbg_if_wait`, `dbg_if_lsu` and `dbg_if_kill` outputs separate fetch
  waits, load/store overlap and discarded refill demands. See the
  [DE25 counter definitions](../de25/README.md#frame-counters).

DE25 uses synchronous `3:2` `ppc_clk : machine_clk` operation at
`150/100 MHz` for both Step 1.0 and Step 1.5. The
[system timing controls](../sys/README.md#clocking-and-raster-timing)
set the guest timebase and line pacing. The 603e is not cycle-exact.
See the [isolated CPU measurements](../../fit/ppc603e/RESULTS.md)
for the configuration of each fit.

## How it works

| File | Contents |
| --- | --- |
| `ppc603e_pkg.sv` | Shared types, MSR/SRR1/HID0/SPR constants, decoded control struct |
| `ppc603e_sdpram.sv` | Simple dual-port registered-read RAM primitive (infers M20K) |
| `ppc603e_decode.sv` | Combinational decoder for UISA integer + FP + implemented OEA ops |
| `ppc603e_regfile.sv` | 64×32 GPR + `MSR[TGPR]` shadow r0–r3 file (3× `ppc603e_sdpram`) with registered-read bypass |
| `ppc603e_fpr.sv` | 32×64 FPR file (3× `ppc603e_sdpram` banks in M20K) |
| `ppc603e_alu.sv` | Add/sub/neg/carry/overflow, logical, `extsb`/`extsh`, `cntlzw`, compares, trap |
| `ppc603e_rotate.sv` | `rlwinm`, `rlwimi`, `rlwnm`, `slw`, `srw`, `sraw`, `srawi` |
| `ppc603e_muldiv.sv` | 3-cycle pipelined 32×32 multiplier (2 DSP) and iterative radix-2 divider |
| `ppc603e_fp_cvt.sv` | IEEE-754 single/double conversion and packing helpers |
| `ppc603e_fp_mul.sv` | Pipelined 53×53 significand multiplier (1 DSP) |
| `ppc603e_fp_div.sv` | Two-bit restoring significand divider |
| `ppc603e_fp_rsqrte.sv` | Reciprocal square-root estimate LUT (`frsqrte`) |
| `ppc603e_fpu.sv` | Area-folded IEEE FP64 FPU (2× 112-bit accumulators, multi-cycle `{16, 8, 1}` right shifter, FMA, rounding modes, FPSCR, FPRF/CR1, FP exceptions) |
| `ppc603e_mmu.sv` | 4-entry BAT matcher, `ppc603e_tlb` (64-entry 2-way M20K), primary/secondary PTEG hash |
| `ppc603e_icache.sv` | 16 KiB 4-way VIPT I-cache (`u_meta` M20K for valid+PLRU, 128-cycle clear loop, `ICFI`/`ILOCK`/`icbi`) |
| `ppc603e_dcache.sv` | 16 KiB 4-way VIPT D-cache (WB/WT, MLAB for way tags and valid+dirty+PLRU, 128-cycle clear loop, `DCFI`/`DLOCK`/`dcbf`/`dcbst`/`dcbi`/`dcbz`) |
| `ppc603e_lsu.sv` | 64-bit big-endian LSU, split load/store 64-bit byte rotators, staged first-beat DBAT (`bat_pa_q`/`bat_wimg_q`), misaligned splitting, `lmw`/`stmw`, `lsw*`/`stsw*`, `lwarx`/`stwcx.`, `eciwx`/`ecowx`, cache ops, DBAT + DTLB |
| `ppc603e_spr.sv` | MSR, CR, XER, LR, CTR, SPRG0–3, SRR0/1, DAR, DSISR, DEC, TBL/TBU, PVR, HID0/1, IABR, EAR, DMISS/DCMP/IMISS/ICMP/HASH1/HASH2/RPA, BAT/SDR1/SR storage, `icfi_pulse`/`dcfi_pulse` |
| `ppc603e_except.sv` | Exception priority, `MSR[IP]` vector base, `SRR0`/`SRR1`/`MSR` update, `MSR[TGPR]` entry/exit |
| `ppc603e.sv` | 5-stage in-order pipeline (IF, ID, EX, MEM, WB) with full forwarding, 1-entry `imtlb`, `MSR[POW]` halt, `checkstop` |

- **Pipeline.** Single-issue, in-order IF/ID/EX/MEM/WB with forwarding from
  EX/MEM and MEM/WB into EX, plus operand-register refresh while EX is stalled.
  The I-cache records targets of relative B within the same aligned
  128 KiB region and relative BC within the same 4 KiB page. A saved
  target reuses redundant displacement sign bits. Each way restores
  the original instruction and checks for a taken branch within the
  page in parallel with tag lookup. Only an eligible hit can use that
  result. Bypass and refill words pass through unchanged. A branch to
  another page needs real mode or a matching instruction BAT. An
  ordinary `blr` can use LR when older writers have resolved. EX can
  supply a link from an older branch directly.
  For a conditional branch the cache predicts backward taken and forward untaken,
  reversing that choice when a two-bit counter records repeated
  disagreement. The 4,096 counters are indexed by PC bits 13..2.
  Branches resolve in EX, including recovery to the fall-through when
  a predicted branch is untaken. Serialising
  instructions (`mtmsr`, `rfi`, `sync`, `isync`, `eieio`, cache ops,
  `lmw`/`stmw`, `lsw*`/`stsw*`, `lwarx`/`stwcx.`, `tlbie`/`tlbsync`/`tlbld`/`tlbli`,
  and `mfspr`/`mtspr` other than XER/LR/CTR) drain the pipeline before running.
  A plain scalar transfer can leave EX while it waits for memory. MEM
  keeps its PC and instruction until the last reply or a fault. An
  independent non-branch successor can execute on that last reply.
  Two pairs of data BAT entries select their physical tags, cache
  attributes and permissions in parallel. The lowest matching entry
  wins, and a miss cannot authorize a probe.
  During an early BAT lookup the registered probe selects the translated
  tag directly. Its enable lasts one cycle per eligible start, including
  back-to-back starts. Line operations clear only the beat index.
  The LSU checks successor hazards in parallel with the D-cache hit.
  A missing last reply still blocks both issue and advancement while
  an older transfer is in MEM. A scalar held in EX can advance on its
  own last reply. Other transfers must wait for completion.
  Branches wait for `mem_ahead` to clear so D-cache acks never feed
  branch redirects. Integer trap instructions (`tw`/`twi`) evaluate
  their 32-bit compare in a second registered cycle (`trap_eval_valid`)
  so traps stay off the register-file to exception/redirect paths.
  A load result is available on the following cycle through the LSU bypass.
  Stores and floating loads with update carry the effective address
  in the pipeline GPR destination. Integer loads with update stay in EX
  to write the load and address separately. Reservations, string
  operations and single stepping also keep the transfer in EX.
  On a fault, older results and posted writes drain
  before the CPU saves the faulting PC and discards the successor.
- **FPU.** Full IEEE-754 double precision (`fadd`/`fsub`/`fmul`/`fdiv`/`fmadd`/
  `fmsub`/`fnmadd`/`fnmsub`/`fres`/`frsqrte`/`fsel`/`frsp`/`fctiw`/`fctiwz`/
  `fmr`/`fneg`/`fabs`/`fnabs`/`fcmpu`/`fcmpo`, single/double loads & stores,
  `stfiwx`, all FPSCR ops). All 4 rounding modes, denormals, signed zeros,
  infinities, NaNs, `FPSCR[FPRF]`, `CR1`, and enabled FP program exceptions
  (`VE`, `OE`, `UE`, `ZE`, `XE` with `FE0`/`FE1`).
  A load can feed any of the three FP operands or a store on its write edge.
  The LSU can hold one load result while a divide delays the consumer.
  When a transfer is already in MEM and an FP load is in EX, an FP
  reader waits in ID for the load to complete. Its register read then
  includes the earlier result even if the second load hits on the next
  clock.
  Integer conversions use the alignment shifter on issue and a byte
  shift on the following clock, retaining guard, round and sticky bits.
  Each divider step produces two bits. A single result uses 28 bits and
  the nonzero remainder as sticky. This covers the possible one-bit
  normalization shift, the 24-bit significand and the rounding bits.
  Double results use all 56 quotient bits.
  The LSU registers the sign, exponent, coarse fraction and remaining
  zero-to-seven-bit shift together on a single load. Writeback and the
  bypass paths use the same normalized result. Double loads use a zero
  shift and preserve the entire payload.
  Nonzero subnormal operands normalize in parallel at one bit per clock.
  Normal adds, normalized subnormals and fused products share the
  magnitude comparator and aligner. The arithmetic unit aligns the first
  seven positions while selecting the larger magnitude and records any
  discarded product bits for rounding. Single-precision adds and subtracts
  can align normal inputs on the acceptance edge in both schedules.
  The 150 MHz schedule registers operands before multiplication.
  With `FOLD_SINGLE=1`, a normal single-precision multiply can start
  on acceptance, including a fused operation with a normal or zero
  addend. A product of two `lfs` values needs only the upper partial product.
  Multiplying two normalized significands places the leading bit at
  position 105 or 104. A normal single product takes its fraction and
  guard bit directly from that alignment, bypassing the sum normalizer.
  An exact sum can round directly or use the cancellation normalizer.
  All paths preserve guard and sticky bits through rounding. Results
  at the exponent limits use the general packer. Both schedules commit
  through `ST_FINISH`.
  Enabling underflow uses a normalized significand and an adjusted
  exponent, even if a wide input still falls below the single-precision
  range after adjustment. Only gradual underflow shifts the significand.
  The `fpu` test checks results, flags, traps, stalls and back-to-back
  acceptance in both configurations against `fpref.py`. It also bounds
  latency in both configurations.
- **MMU.** Separate 4-entry IBAT/DBAT arrays and 64-entry (32 sets × 2 ways)
  software-loaded ITLB/DTLB in M20K, plus a 1-entry instruction micro-TLB.
  The LSU reads the DTLB set on issue and checks the result alongside
  the DBATs. A split, string or multiple transfer preselects the next
  set before crossing a page. A block mapping or segment exception
  takes priority and leaves the DTLB replacement state alone.
  Populates `DMISS`/`DCMP`/`IMISS`/`ICMP`/`HASH1`/`HASH2`/`RPA` and `SRR1`
  (`CR0`, `KEY`, `D/I`, `WAY`, `S/L`), enters `MSR[TGPR]` on `0x1000`/`0x1100`/
  `0x1200`, supports `tlbld`/`tlbli`/`tlbie`/`tlbsync`, treats `tlbia` as
  illegal (`0x0700`), raises DSI (`0x0300`) / ISI (`0x0400`) on protection,
  `T=1` direct-store, `N=1`, and `G=1` fetch violations, and raises alignment
  (`0x0600`) on a segment crossing with a change of `T` outside a BAT.
- **Caches.** 16 KiB 4-way VIPT I-cache and D-cache (32-byte lines, 128 sets,
  PLRU replacement). Data, I-cache tags and the I-cache’s 128×7 valid/PLRU
  array use M20K. The D-cache’s four 128×20 way tag arrays and 128×11
  valid/dirty/PLRU array use MLAB to shorten the path from tag/valid bits
  to load completion and issue. Reads stay registered. Same-set updates bypass the metadata read.
  A 128-cycle loop clears metadata on reset or `HID0[ICFI]`/`HID0[DCFI]`. Honors
  `HID0[ICE/DCE/ILOCK/DLOCK/ICFI/DCFI]`, WIMG `W` (write-through, no
  write-allocate) and `I` (cache-inhibited), and `CI_*`. Implements real
  `dcbf`, `dcbst`, `dcbi` (privileged, discards without WB), `icbi`, and
  `dcbz` (raises `0x0600` when `DCE=0`, `DLOCK=1`, `W=1`, `I=1`, or `CI_*` hits).
  A normal hit returns at tag lookup. Per-way branch hints, peek indices,
  and direction-table indices/write-hazard checks are precomputed in
  parallel with tag comparison and muxed directly by `hit_vec`. Instruction
  hits also read the next sequential word or a predicted branch target,
  including across cache lines. A matching physical tag and page offset let the next
  fetch complete in one clock. A request to a different word, a bypass
  or invalidation discards that prediction.
  In coherent write-through mode, the Model 3 core can post two cacheable
  main RAM stores. The older address, byte mask and data stay on the
  port through acknowledgement. A cache hit can supply updated bytes
  during the wait. Misses, bypasses, cache maintenance and serializing
  instructions wait for both stores. MMIO and reservations stay synchronous.
  A load can probe the next word on the current hit. When both words
  share a set, the cache holds the valid and dirty bits and forwards
  the new PLRU bits. A post can also overlap a probe to a different
  word in the same set. A probe cannot read a word being written.
  A second post or an immediate load can overlap the first post’s
  tag update. For the same word the updated way forwards its merged bytes
  and the other ways read normally. For a shared set, the new metadata
  is forwarded. The system bus can grant the next request as a main
  RAM store completes, preserving the rotating port order.
  A translated probe miss can select a clean victim without a second
  tag lookup. The next instruction can overlap a scalar load if it
  uses independent integer or floating-point operands.
  A coherent load miss starts the stream with the requested 64-bit beat,
  then wraps within the line. The I-cache fills in word order and
  releases the requested word as soon as it arrives. During either
  fill a subsequent cacheable read can consume a later beat when the
  translated address matches and no invalidation intervenes. Other
  requests wait for the line to drain. The tag becomes valid on the
  last beat. Invalidation during a fill prevents installation.
  Write-back mode still completes at the end of the line. The bus
  requests an aligned 32-byte line in both cases so DDR read-ahead
  remains available. While the I-cache is disabled, instruction reads
  of the fixed CROM can reuse the last system response until a new
  system transaction displaces it. Banked ROM and RAM never bypass.
  The `icache` and `dcache` targets in `sim/ppc603e` check latency,
  aliases, line boundaries, invalidation and store ordering.
- **Register readback.** BATs, SPRGs, HID1, SDR1, EAR, RPA and IABR
  retain the full value written by `mtspr` in a shared readback array.
  The segment registers have three independent MLAB read ports:
  instruction fetch (`sr_instr`), LSU translation (`sr_lsu`), and
  serializing `mfsr`/`mfsrin`/TLB-miss handling (`sr_data`), keeping
  register-file forwarding off the DTLB VSID comparator. Writes forward
  for a cycle while the memory updates. Valid bits hide stale entries
  after reset. The `tb-spr` target checks reset and readback for all 25
  SPRs, `step15` `PVR` selection (`32'h0007_1202` vs `32'h0006_0103`),
  direct and indexed reads of all 16 segment registers, and the time
  base aliases.
- **Exceptions.** Full MPC603EUM Table 4-1 set: system reset (`0x0100`),
  machine check (`0x0200`, or `checkstop` when `MSR[ME]=0`), DSI (`0x0300`),
  ISI (`0x0400`), external interrupt (`0x0500`), alignment (`0x0600`), program
  (`0x0700` — FP enabled, illegal, privileged, trap), FP unavailable (`0x0800`),
  decrementer (`0x0900`), system call (`0x0C00`), trace (`0x0D00`), ITLB miss
  (`0x1000`), DTLB load miss (`0x1100`), DTLB store/`C=0` miss (`0x1200`),
  instruction address breakpoint (`0x1300`), and system management interrupt
  (`0x1400`). Vector base is `0xFFF0_0000` (`MSR[IP]=1`) or `0x0000_0000`
  (`MSR[IP]=0`).

## Where the behaviour comes from

- IBM/Motorola *Programming Environments Manual for 32-Bit Implementations of
  the PowerPC Architecture* (MPCFPE32B).
- Motorola *MPC603e RISC Microprocessor User's Manual* (MPC603EUM).
- [Unicorn 2.1.1](https://www.unicorn-engine.org/) (`UC_CPU_PPC32_603E_V4_1`)
  is used **only** as an independent test oracle during image generation,
  paired with `fpref.py` for IEEE-754 correctness where QEMU 5.0 diverges.

## Decisions where the manuals are silent or scope is bounded

- **Decrementer at reset:** `DEC` resets to `32'h7FFF_FFFF` so enabling
  `MSR[EE]` does not immediately wrap.
- **Decrementer interrupt edge:** edge-triggered on the `0→1` transition of
  `DEC[0]` (MSB) during a `tb_tick` decrement. `mtdec` does not set the pending
  latch. The latch clears when entering `EXC_DEC`.
- **Unknown SPRs / `tlbia`:** unimplemented SPRs and `tlbia` raise
  program/illegal (`0x0700`, `SRR1[12]=1`).
- **XER reserved bits:** `mtspr XER` masks writes to `32'hE000_007F` (SO, OV, CA,
  byte count bits 25–31) per MPCFPE32B Table 2-3.
- **MSR writable mask:** `32'h0007_FF72` (`POW`, `TGPR`, `ILE`, `EE`, `PR`,
  `FP`, `ME`, `FE0`, `SE`, `BE`, `FE1`, `IP`, `IR`, `DR`, `RI`). `MSR[POW]`
  gates fetch/dispatch until an enabled interrupt, `sreset_n`, or `mcp_n`
  arrives; `MSR[ILE]` is stored for `rfi`/visibility only.
- **TLB valid/LRU at reset:** cleared to 0 for deterministic simulation; real
  603e software still clears all 32 sets via `tlbie` before enabling translation.
- **`lwarx`/`stwcx.`:** single-core reservation (1 valid bit + 30-bit word
  address), cleared on `stwcx.`; direct-store (`T=1`) checks raise DSI before
  checking reservation.
- **Misaligned accesses.** The LSU splits scalar integer and FP transfers
  at 8-byte boundaries and translates the new page when required.
  `lmw`, `stmw`, `lwarx` and `stwcx.` raise `0x0600` when `ea[1:0] != 0`.

## Documented non-goals

- `MSR[LE]` / little-endian mode (writes ignored).
- `FPSCR[NI]` non-IEEE mode (stored, ignored in IEEE mode).
- Bus snooping / coherency (`GBL` / `M` bit).
- Burst bus transfers (lines fill/write back as 4 sequential 64-bit beats).
- Cycle accuracy relative to MPC603e.
- `RID` external bus tag on `eciwx`/`ecowx` (`EAR[E]` enable check is enforced).

## Tests

`make -C cores/fes-model3/sim/ppc603e test` runs without network, Unicorn, or
Docker using the committed `images.tar.xz` (3.1 MiB). Verified with **0
warnings** and bit-exact identical cycle/retired/cache-stat counts on both
**Verilator 5.032** and **Verilator 5.054** (FES CI pin):

| Target | Result | Verilator 5.032 / 5.054 notes |
| --- | --- | --- |
| `lint` | Pass (`-Wall`) | Clean, 23 modules (5.032) / 24 (5.054), 0 warnings |
| `fpref-selftest` | Pass | 100,000 random double pairs (`add`/`sub`/`mul`/`div` + `math.fma`) |
| `random` (no waits) | **20,000 / 20,000** | 18,017,473 cycles, 8,663,344 retired |
| `random` (`--waits`) | **20,000 / 20,000** | 30,169,864 cycles, 8,663,344 retired |
| `random` (`--waits --irq`) | **20,000 / 20,000** | 39,678,048 cycles, 9,769,900 retired |
| `random` (`--waits --irq --tb`) | **20,000 / 20,000** | 39,756,847 cycles, 9,779,371 retired |
| `fprandom` (no waits) | **20,000 / 20,000** | 7,183,764 cycles, 1,780,057 retired |
| `fprandom` (`--waits`) | **20,000 / 20,000** | 9,305,035 cycles, 1,780,057 retired |
| `fprandom` (`--waits --irq`) | **20,000 / 20,000** | 12,265,325 cycles, 2,125,072 retired |
| `fprandom` (`--waits --irq --tb`) | **20,000 / 20,000** | 12,286,561 cycles, 2,127,580 retired |
| `except` | **Pass** | 2,757 cycles, 838 retired |
| `exc2` | **Pass** | 3,992 cycles, 1,245 retired (`TGPR`, `POW`, `EAR`/`eciwx`/`ecowx`, `IABR`, `SMI`, `SRESET`, `MCP`, trace) |
| `ckstp` | **Pass** | Checkstop in 72 cycles, 36 retired (`MCP` with `MSR[ME]=0`) |
| `fp` | **Pass** | 2,280 cycles, 646 retired (also passes Unicorn 603e; covers `VE`/`OE`/`UE`/`ZE`/`XE` traps, exact tiny `UE`, `RM` `-0.0`, `fnmadd`/`fnmsub` cancellation sign, `fctiw`/`fctiwz` in all 4 modes, `fsel`, `lfs`/`stfs` denormals, misaligned FP) |
| `mmu` | **Pass** | 118,897 cycles, 50,488 retired (IBAT/DBAT + `PR=1` check, ITLB/DTLB misses, `PIH` tag match, `KEY`/`PP=00`/`PP=01`, `C=0`, `T=1`, `N=1`, `G=1`, `tlbie`, `TGPR` preservation, physical `lwarx`/`stwcx.` reservation across remap & alias, `rfi` `IR` 1→0 fetch safety, page/T-bit crossing alignment) |
| `cache` | **Pass** | 3,457 cycles, 630 retired (I hit 585/75 = 88.6%, D hit 16/31 = 34.0%; WB/WT/CI, `dcbf`/`dcbst`/`dcbi`/`icbi`/`dcbz`, `ILOCK`/`DLOCK`, `DCFI` discard, user-mode `dcbi` priv) |
| `prog` (plain / `--waits --irq --tb`) | **Pass (`0x5d98295b`)** | 37,022 / 24,202 · 91,444 / 26,677 |
| `prog-mmu` (plain / `--waits --irq --tb`) | **Pass (`0x5d98295b`)** | 41,160 / 24,226 · 97,106 / 26,899 |
| `prog-mmu-cache` (plain / `--waits --irq --tb`) | **Pass (`0x5d98295b`)** | 84,338 / 24,234 (I **99.8%**, D **99.2%**) · 117,769 / 28,502 (I **99.8%**, D **99.2%**) |
| `fptorture` (plain / `--waits --irq --tb`) | **Pass (`0x94045b6f`)** | 40,983 / 3,345 · 45,433 / 3,759 |
| `fptorture-mmu` (plain / `--waits --irq --tb`) | **Pass (`0x94045b6f`)** | 42,355 / 3,369 · 58,637 / 4,986 |

### Unicorn 2.1.1 / QEMU 5.0 FP oracle overrides

During `fprandom` generation (`gen.py --fp` with `fpref.py`), `fpref.py` overrode
Unicorn 2.1.1 (QEMU 5.0) outputs where QEMU diverges from MPCFPE32B / IEEE-754:

| Override reason | Count |
| --- | ---: |
| `fpscr_fr` | 2,328 |
| `fpscr_fx` | 867 |
| `mtfsf_fi` | 132 |
| `val_fctiwz` | 109 |
| `val_frsqrte` | 91 |
| `val_fctiw` | 61 |
| `fcmpo_c` | 33 |
| `mtfsfi_fi` | 26 |
| `val_frsp` | 20 |
| `mtfsb1_fi` | 15 |
| `val_fres` | 12 |
| `mtfsb1_ni` | 11 |
| `fcmp_fx` | 3 |

Undefined-result masks applied by `gen.py`:

- `r11` and `CR0[LT,GT,EQ]` for `divw` when `rB == 0` or `rA == 0x8000_0000 && rB == 0xFFFF_FFFF`, and `divwu` when `rB == 0`.
- `CR0[LT,GT,EQ]` for `mulhw.`/`mulhwu.` (`Rc=1`; undefined on 603e per MPC603EUM).
- `XER[3:24]` (`~32'hE000_007F`).

**Mutation spot-check:** **30 / 30** single-line RTL mutations killed across FPU
(8), MMU (8), caches/cache ops (8), and new exceptions/`TGPR`/`EAR` (6). The
initial run killed 20/30; strengthening `fp.S`, `mmu.S`, and `cache.S` (and
disambiguating one duplicate mutation pattern) closed all 10 survivors with zero
RTL changes.

To regenerate `images.tar.xz`, run `make images UNICORN_PY=/path/to/venv/bin/python`
with `unicorn==2.1.1` and the `fes-model3-ppc-cross:local` Docker image.

## Quartus Pro 26.3 out-of-context fit (Agilex 5)

Device: `A5EB013BB23BE4SCS` (46,800 ALMs, 358 M20K, 188 DSP).
Gates: `u_cpu` ≤ **9,000 ALMs**; all published corners pass at **66.67 MHz**
(target **100 MHz**). Full breakdown: [RESULTS.md](../../fit/ppc603e/RESULTS.md).

| Phase | Head SHA | `u_cpu` ALMs | Regs | M20K | DSP | Min Rest. Fmax (MHz) | Status |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| Baseline (int only) | `10f27a1` | 4,322.5 | 4,722 | 2 | 2 | 116.93 | **PASS** |
| Phase 2 (FPU, unoptimised) | `d1c41bd` | 10,428.8 | 9,747 | 6 | 3 | 111.21 | FAIL area |
| Phase 2+3a (FPU opt, TGPR) | `f0fb76f` | 9,364.5 | 11,428 | 6 | 3 | 107.67 | FAIL area |
| Phase 3 (MMU + GPR BRAM) | `1523313` | 8,801.9 | 9,945 | 17 | 3 | 102.38 | FAIL area (8,300 gate) |
| Phase 3 (MMU + FPU/LSU/pipe opt) | `bc4073f` | 7,967.4 | 6,986 | 17 | 3 | 113.08 | **PASS** |
| Phase 4 (caches, FF valid/dirty) | `ef0e8ab` | 12,555.8 | 9,129 | 43 | 3 | 108.05 | FAIL area |
| Phase 4 (caches, M20K meta) | `70b4a07` | 8,592.5 | 7,158 | 43 | 3 | 109.76 | **PASS** |
| Phase 4 (Codex R1 P2 fixes) | `856f39f` | 8,616.1 | 7,159 | 43 | 3 | 107.53 | **PASS** |
| **Phase 4 (Codex R2 P2 fix — final)** | **`4b6ec11`** | **8,617.0** | **7,162** | **43** | **3** | **113.07** | **PASS** |

Final fit (`4b6ec11`): **383.0 ALMs** under the 9,000-ALM budget, **+1.156 ns**
worst setup slack, **+0.009 ns** worst hold slack, **+4.468 ns** worst min pulse
slack across all 4 published corners (`Slow fix4 100C`, `Slow fix4 0C`,
`Slow fix4a 0C`, `Fast fix4 0C`).
