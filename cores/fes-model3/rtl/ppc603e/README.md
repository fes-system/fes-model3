# FES PowerPC 603e (integer core)

A from-scratch, reusable 32-bit PowerPC 603e integer core written for FES. It
contains no RTL or microcode from another core.

It has only run in simulation. It has not been through Quartus and has not been
on a board.

## Using it

`ppc603e.sv` is the top level.

- **Parameter.** `PVR_VAL` sets the read-only Processor Version Register (default
  `32'h0007_1202`, the MPC603r / "Goldeneye" 2.1 PVR that Supermodel supplies for
  Model 3 Step 1.0; MPC603e / "Stretch" 1.3 is `32'h0006_0103`).
- **Clock and reset.** Single rising-edge `clk`, synchronous active-high `rst`.
  `tb_tick` advances the 64-bit timebase (`TBL`/`TBU`) and the decrementer
  (`DEC`); on real hardware it pulses at bus clock / 4. `int_n` is an active-low
  level external interrupt input.
- **Instruction port.** 32-bit word-aligned (`i_req`, `i_addr[31:2]`, `i_ack`,
  `i_rdata[31:0]`). `i_req` and `i_addr` stay stable until `i_ack`. Any number
  of wait cycles is allowed. If a branch, `rfi`, or exception redirects while a
  fetch is in flight, the core keeps `i_req` and `i_addr` stable until `i_ack`,
  discards that word, and then issues the redirected fetch.
- **Data port.** 64-bit big-endian (`d_req`, `d_we`, `d_addr[31:3]`, `d_be[7:0]`,
  `d_wdata[63:0]`, `d_ack`, `d_rdata[63:0]`). Byte offset 0 maps to `d_be[7]` and
  bits `[63:56]`; byte offset 7 maps to `d_be[0]` and bits `[7:0]`. The port is
  64 bits wide for the 603e bus and future double-precision FP loads/stores.
- **Trace.** `dbg_retire`, `dbg_pc[31:0]`, and `dbg_inst[31:0]` pulse for one
  cycle on each retired instruction (not on faulting instructions).

Target clock is 100 MHz on Agilex 5 (Model 3 Step 1.0 runs at 66 MHz). This is
not a cycle-exact 603e.

## How it works

| File | Contents |
| --- | --- |
| `ppc603e_pkg.sv` | Shared types, MSR/SRR1/SPR constants, decoded control struct |
| `ppc603e_decode.sv` | Combinational decoder for UISA integer + implemented OEA ops |
| `ppc603e_regfile.sv` | 32×32 GPR file, 3 read ports, 1 write port (replicated LUT RAM/MLAB) |
| `ppc603e_alu.sv` | Add/sub/neg/carry/overflow, logical, `extsb`/`extsh`, `cntlzw`, compares, trap |
| `ppc603e_rotate.sv` | `rlwinm`, `rlwimi`, `rlwnm`, `slw`, `srw`, `sraw`, `srawi` |
| `ppc603e_muldiv.sv` | 3-cycle pipelined 32×32 multiplier (DSP-inferred) and iterative radix-2 divider |
| `ppc603e_lsu.sv` | 64-bit big-endian LSU, misaligned splitting, `lmw`/`stmw`, `lsw*`/`stsw*`, `dcbz`, `lwarx`/`stwcx.` |
| `ppc603e_spr.sv` | MSR, CR, XER, LR, CTR, SPRG0–3, SRR0/1, DAR, DSISR, DEC, TBL/TBU, PVR, HID0/1, BAT/SDR1/SR storage |
| `ppc603e_except.sv` | Exception priority, `MSR[IP]` vector base, `SRR0`/`SRR1`/`MSR` update |
| `ppc603e.sv` | 5-stage in-order pipeline (IF, ID, EX, MEM, WB) with full forwarding |

- **Pipeline.** Single-issue, in-order IF/ID/EX/MEM/WB with forwarding from
  EX/MEM and MEM/WB into EX, plus operand-register refresh while EX is stalled
  so retiring producers are never lost. Branches resolve in EX with static
  not-taken prediction. Serialising instructions (`mtmsr`, `rfi`, `sync`,
  `isync`, `eieio`, `dcbz`, `lmw`/`stmw`, `lsw*`/`stsw*`, `lwarx`/`stwcx.`,
  and `mfspr`/`mtspr` other than XER/LR/CTR) drain the pipeline before running.
- **Misaligned accesses.** Single integer loads/stores that cross an 8-byte
  boundary are split in hardware into two aligned 64-bit bus accesses. `lmw`,
  `stmw`, `lwarx`, and `stwcx.` raise an alignment exception (`0x0600`) when
  `ea[1:0] != 0`.
- **Exceptions.** Reset (`0x0100`), alignment (`0x0600`), program illegal /
  privileged / trap (`0x0700` with `SRR1` bits 12/13/14), FP unavailable
  (`0x0800`), decrementer (`0x0900`), system call (`0x0C00`), external interrupt
  (`0x0500`). Vector base is `0xFFF0_0000` when `MSR[IP]=1` (reset state) and
  `0x0000_0000` when `MSR[IP]=0`.

## Where the behaviour comes from

- IBM/Motorola *Programming Environments Manual for 32-Bit Implementations of
  the PowerPC Architecture* (MPCFPE32B).
- Motorola *MPC603e RISC Microprocessor User's Manual* (MPC603EUM).
- [Unicorn 2.1.1](https://www.unicorn-engine.org/) (`UC_CPU_PPC32_603E_V4_1`)
  is used **only** as an independent test oracle during image generation.

## Decisions where the manuals are silent or scope is bounded

- **Decrementer at reset:** `DEC` is undefined at reset per MPC603EUM; it resets
  to `32'h7FFF_FFFF` so enabling `MSR[EE]` does not immediately wrap.
- **Decrementer interrupt edge:** edge-triggered on the `0→1` transition of
  `DEC[0]` (MSB, Verilog bit 31) during a `tb_tick` decrement. `mtdec` does not
  set the pending latch. The latch clears when the core enters `EXC_DEC`.
- **Unknown SPRs:** `mfspr` or `mtspr` targeting an unimplemented SPR raises a
  program/illegal exception (`0x0700`, `SRR1[12] = 1`).
- **Floating-point opcodes:** while `MSR[FP]=0`, all FP opcodes (primary
  opcodes 48–55, 59, 63, and primary 31 indexed FP loads/stores) raise FP
  unavailable (`0x0800`). While `MSR[FP]=1`, they raise program/illegal
  (`0x0700`, `SRR1[12] = 1`) until the FPU lands in M1b.
- **Cache management ops:** `dcbf`, `dcbst`, `dcbt`, `dcbtst`, `icbi`, and
  privileged `dcbi` execute as no-ops (no caches yet). `dcbz` zeroes the aligned
  32-byte line via four 64-bit writes.
- **XER reserved bits:** `mtspr XER` masks writes to `32'hE000_007F` (SO, OV, CA,
  and byte count bits 25–31) per MPCFPE32B Table 2-3.
- **PVR default:** `32'h0007_1202` (MPC603r / Step 1.0 in Supermodel); override
  with `PVR_VAL` for MPC603e (`32'h0006_0103`) or other 603-family parts.
- **MSR writable mask:** `32'h0003_FF72` (stores `TGPR`, `ILE`, `EE`, `PR`, `FP`,
  `ME`, `FE0`, `SE`, `BE`, `FE1`, `IP`, `IR`, `DR`, `RI`; ignores `POW` and
  `LE`).
- **Alignment exceptions:** taken for misaligned `lmw`, `stmw`, `lwarx`, and
  `stwcx.`. `lswi`/`lswx`/`stswi`/`stswx` execute byte-by-byte without an
  alignment exception in big-endian mode.
- **`lwarx`/`stwcx.`:** single-core reservation (1 valid bit + 30-bit word
  address), cleared on `stwcx.`.

## Not in this PR yet

- IEEE FP64 FPU (FPRs, FPSCR, all FP instructions — M1b).
- Address translation: `MSR[IR]`/`MSR[DR]` are stored but ignored (effective
  address = physical address). BAT, SDR1, and SR0–15 are storage only (M1c).
- 16 KiB I/D caches (M1c).
- Little-endian mode (`MSR[LE]` write ignored).
- Machine check, ISI, DSI, and 603e software TLB-miss exceptions.
- Power management (`MSR[POW]`).

## Tests

`make -C cores/fes-model3/sim/ppc603e test` runs without network, Unicorn, or
Docker using the committed `images.tar.xz` (2.1 MiB). Verified on both
**Verilator 5.032** and **Verilator 5.054** (FES CI pin):

| Target | Result | Notes |
| --- | --- | --- |
| `lint` | Pass (`-Wall`) | Clean on 5.032 and 5.054 |
| `random` (no waits) | **20,000 / 20,000** | 18.76M cycles, 9.06M retired |
| `random` (`--waits`) | **20,000 / 20,000** | 31.38M cycles, random waits on both ports |
| `random` (`--waits --irq`) | **20,000 / 20,000** | 41.28M cycles, 1.15M extra IRQ-handler insns retired |
| `random` (`--waits --irq --tb`) | **20,000 / 20,000** | 41.34M cycles, toggling `tb_tick` |
| `except` | **Pass** | 2,539 cycles, 807 retired (`MSR[IP]=1/0` high/low vector check, `sc`, `tw`/`twi`, illegal, unknown SPR, FP unavail, FP w/ `MSR[FP]=1`, misaligned `lmw`/`stmw`/`lwarx`/`stwcx.` with `DAR` & `DSISR`, `dcbz`, back-to-back store-data/load-base forwarding, `lwarx`/`stwcx.`, `lswi`/`stswi`/`lswx`, external IRQ, DEC wrap, user-mode priv faults) |
| `prog` (plain) | **Pass (`0x5d98295b`)** | 37,022 cycles, 24,202 retired (**1.53 CPI** on `-O2` GCC code: 64-bit mul/div, sort, struct copies, CRC32, byte-swap, misaligned accesses) |
| `prog` (`--waits --irq --tb`) | **Pass (`0x5d98295b`)** | 91,444 cycles, 26,677 retired |

Undefined-result masks applied by `gen.py` itself:

- **`r11` (destination) and `CR0[LT,GT,EQ]`** for `divw` when `rB == 0` or
  `rA == 0x8000_0000 && rB == 0xFFFF_FFFF`, and `divwu` when `rB == 0`
  (architecturally undefined in MPCFPE32B).
- **`CR0[LT,GT,EQ]`** for `mulhw.`/`mulhwu.` (`Rc=1`; undefined on 603e per
  MPC603EUM).
- **`XER[3:24]`** (`~32'hE000_007F`): reserved bits in MPCFPE32B Table 2-3.

To regenerate `images.tar.xz`, run `make images UNICORN_PY=/path/to/venv/bin/python`
with `unicorn==2.1.1` (venv) and the `fes-model3-ppc-cross:local` Docker image
(`gcc-powerpc-linux-gnu`, `binutils-powerpc-linux-gnu`).

**Mutation spot-check:** 30 of 30 single-line RTL edits failed the test suite (29/30 on the first run; the single survivor swapping the `MSR[IP]` vector base revealed that `vec_hi` and `vec_lo` stubs wrote the same offset in `program.S`, which now records `EXC_VEC_HI` and kills the mutant). All edits were reverted.

## Size (rough estimate, no Quartus yet)

Synthesised with the cached Yosys (`e240a4653`) using
`synth_intel_alm -family cyclonev -top ppc603e`:

| Resource | Count |
| --- | --- |
| `MISTRAL_ALUT2/3/4` | 504 / 920 / 1,370 |
| `MISTRAL_ALUT5/6` | 2,234 / 728 |
| `MISTRAL_ALUT_ARITH` | 999 |
| `MISTRAL_NOT` | 165 |
| `MISTRAL_FF` | 3,472 |
| `MISTRAL_MLAB` | 32 |
| `MISTRAL_M10K` | 2 |
| `MISTRAL_MUL18X18` / `MUL27X27` | 2 / 2 |

That is roughly **3,500–4,500 Cyclone V ALMs** (before FPU, MMU, and caches),
comfortably inside the ~6,000-ALM integer-core budget. Yosys does not target
Agilex 5; the real M1 gate is an out-of-context Quartus Pro 26.3 fit on
`A5EB013BB23BE4SCS` after M1b (FPU) and M1c (MMU + caches) land.
