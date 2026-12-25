# DE25-Nano Option 2 Managed Fit & Live Kit Bring-Up (`fes.model3`)

- **PR:** `fes-system/fes-model3#8` (branch `de25/step1-kit-option2`)
- **RBF Build Commit:** `8cb5be57e222a06a22e6c6c719832242a6bcf784` (with SDC/QSF fixes in `4e287878151bc95279da6fb5f209e61f95de7f68`)
- **FES Pinned Revision:** `34353e9ef160681369f46dceedf5ea997dd51df3`
- **Toolchain:** Quartus Prime `26.3.0 Build 114 10/14/2026 SC Pro Edition`
- **Device:** Agilex 5 `A5EB013BB23BE4SCS`
- **Profile & ABI:** `de25-linux-computer-v1` / `fes.computer 1.0` + `fes.video.session-display 1.0` + `fes.fabric.de25-scanout 1.3` + `fes.fabric.de25-hps-window 1.0` + `fes.memory.hps-ddr 1.0` + optional `fes.capture.de25-native 1.0`
- **Fitter Status:** `Successful - Fri Dec 25 12:35:47 2026`

## Device Utilization (`golden_top.fit.summary`)

| Resource | Used | Available | Utilization | Remaining |
| --- | ---: | ---: | ---: | ---: |
| **ALMs** | `39,562` | `46,800` | `85 %` | **`7,238`** |
| **Dedicated logic registers** | `44,234` | — | — | — |
| **RAM blocks (M20K)** | `107` | `358` | `30 %` | **`251`** |
| **Block memory bits** | `826,920` | `7,331,840` | `11 %` | `6,504,920` |
| **DSP blocks** | `41` | `188` | `22 %` | **`147`** |
| **Total pins** | `356` | `351` | `101 %` | — |
| **HSSI HPS** | `1` | `1` | `100 %` | — |
| **PLLs** | `5` | `11` | `45 %` | **`6`** |

## 4-Corner Final STA (`golden_top.sta.summary`)

All 75 summary entries pass with **`0` failing endpoints** and **`TNS = 0.000`**.

| Clock / Check | Slack | Fmax | TNS | Worst Corner |
| --- | ---: | ---: | ---: | --- |
| Setup `fes_machine_pll\|machine_pll_outclk0` | **`+0.388 ns`** | **`104.04 MHz`** | `0.000` | `Slow fix4 0C Model` |
| Setup `HDMI_TX_CLK` | **`+0.797 ns`** | — | `0.000` | `Slow fix4 100C Model` |
| Setup `fes_video_inst\|video_clock\|iopll_0_outclk0` | **`+3.154 ns`** | **`289.6 MHz`** | `0.000` | `Slow fix4 0C Model` |
| Setup `pll_inst\|iopll_0_outclk0` | **`+3.434 ns`** | **`152.3 MHz`** | `0.000` | `Slow fix4 0C Model` |
| Setup `fes_video_inst\|video_clock\|iopll_0_refclk` | **`+16.223 ns`** | — | `0.000` | `Slow fix4a 0C Model` |
| Setup `adv7513_config` | **`+16.671 ns`** | — | `0.000` | `Slow fix4 0C Model` |
| Setup `fes_machine_pll\|machine_pll_outclk1` | **`+80.386 ns`** | `1055.97 MHz` (`418.41 MHz` MPW) | `0.000` | `Slow fix4 0C Model` |
| Hold `fes_machine_pll\|machine_pll_outclk0` | **`0.000 ns`** | — | `0.000` | `Fast fix4 0C Model` |
| Hold `pll_inst\|iopll_0_outclk0` | **`+0.004 ns`** | — | `0.000` | `Fast fix4 0C Model` |
| Hold `adv7513_config` | **`+0.019 ns`** | — | `0.000` | `Slow fix4a 0C Model` |

## Exported `.fcore` Package (`format = 2`, deterministic ustar)

| Field | Value |
| --- | --- |
| `core_id` | `fes.model3` |
| `package_id` | `a8765e13929b627813b7aff25e7a09803ff329b2154e61ed2307c174c99f6cc5` |
| `build_id` | `8150583878869435eb894c38a160fbad` |
| `recipe_sha256` | `713e1deec086288456382bf3c32d1347cd97d1ad3cd7ca1ab7bf9224b64db55c` |
| `sof_sha256` | `efcfdf1dcc1e6506aa6d79452f68fbb0ab57ed689cef004ea46290deb9f5a6c2` |
| `rbf_sha256` | `88fd4592a9150169fc824c36fadee7884f7800127ae35cb4470d83a7c442d163` |
| `rbf_bytes` | `3,719,168` |
| `fcore_sha256` | `2c169a65212a6e781cc3ecc2ed3c387375c63eefe2507e4f7f13a90ec4fd888c` |

## Live DE25-Nano Silicon Runs

Zero FES runtime, OS, or kernel edits were required: `fes.model3` was admitted directly under `de25-linux-computer-v1` with `fes.capture.de25-native 1.0`. Both runs restored cleanly (`restore_verified: true`, `boot_id_changed: false`, attempt 1).

| Field | Round 1 (`TRWU8J8G` / `de25-j8g`) | Round 2 (`TRWU8CBL` / `de25-cbl`) |
| --- | --- | --- |
| Tested commit (`head` / `live_head`) | `4e287878151bc95279da6fb5f209e61f95de7f68` | `499bf5477f806a8466abf0abde379693532b7655` |
| `dirty` / `head_match` | `false` / `true` | `false` / `true` |
| `m3_kit_loader` SHA-256 | `e6a139e36b09a92b8da7d9869d1f6e0a39a7ca56fa8fcbaaff5dc8a32672d9a2` | `9e47b3957e5b599d9309bdb588283b2d92d9d7de61e9e0b49875aaec2e56d5be` |
| Window (`+02:00`) | `2026-12-25T12:50:27` → `12:51:28` | `2026-12-25T13:19:36` → `13:20:58` |
| `restore_verified` | `true` (attempt 1) | `true` (attempt 1) |
| Harness `verdict.json` | `FAIL` (Test A `px_3d_red == 0` gate) | `FAIL` (Test A `px_3d_red == 0` gate) |

### Test A — Synthetic Bring-Up (`diag`)

- Both kits calibrated LPDDR4 Bank B (`mem_rdy=1`, `grant=1`), brought up `M3H1`/`M3L1`, streamed bit-exact 2D FG magenta (`1,024` px) over 2D BG blue (`189,440` px) at `496×384` (`source=raw`) with `axi_fault=0`, `checkstop=0`, `CAP_DROPPED=0` (`43` frames on J8G, `52` frames on CBL).
- Round 2 DMA readbacks confirmed 53C810A DMA landed in Real3D RAMs:
  - `DIAG_BRAM`: `scsi_cnt=0x01000000`, `dstat=0x84000000`, `vbl_cnt=0x39000000`, `los0=0x00000000`
  - `DIAG_R3D`: `vp=[0x00000000 0x01000000 0x00000100]`, `cn0=0x00000012`, `mat0=0x00000000`, `poly=[0x80000000 0x00000056]`, `vrom=[0x00001010 0x01E00000]`
- Synthetic triangle rasterization stayed at `TRIS=0`, `PX=0`, so `verdict.json` accurately records `verdict: "FAIL"` on the `px_3d_red` gate.

### Test B — Real Virtua Fighter 3 (`vf3.zip`, Bank B ROMs)

- Bank B streaming throughput (`M3H1` LWH2F cursor bridge, 168 MiB total, all readbacks OK):
  - `fixed_crom.bin` (8 MiB → `0x00800000`): `9.69 MB/s` (J8G) / `9.57 MB/s` (CBL)
  - `vrom.bin` (32 MiB → `0x04000000`): `11.19 MB/s` (J8G) / `11.16 MB/s` (CBL)
  - `banked_crom.bin` (2×64 MiB → `0x08000000`, `0x0C000000`): `10.15` & `11.15 MB/s` (J8G) / `11.19` & `11.19 MB/s` (CBL)
- Round 1 (10s window on J8G): exited ~9s power-on delay loop, hit live IRQ (`ST=0x13`), reached `PC=0x0001E930`, retired `188,129,868` instructions, `244` `FVC1` frames, `CAP_DROPPED=0`, `axi_fault=0`, `checkstop=0`.
- Round 2 (30s window on CBL, visually inspected `source=raw` `496×384` + `display` `1280×720`):
  - `t=12s` / `t=18s`: arcade `WARNING / THIS GAME IS TO BE USED ONLY IN JAPAN. ... SEGA ENTERPRISES, LTD.`
  - `t=24s`: `SEGA™ Presents` + `Credit 0/2`
  - `t=30s`: `SEGA™ Presents` + `Insert Coin(s)` + `Credit 0/2`, plus pillarboxed `1280×720` display output via the shared CPU-HDMI worker.
  - Telemetry at `t=30s`: `RETIRE=548,958,144`, `TRIS=104 -> 131`, `PX=4 -> ... -> 182`, `FRAMES=413`, `CAP_DROPPED=0`, `axi_fault=0`, `checkstop=0`.
  - Bank B diagnostic words at `t=30s`: `0x014F8000=0x00200020`, `0x01500000=0x00008000`, `0x02400000=0x00000318`, `0x02400004=0x00800038`, `0x02000400=0x00000000`.

## Known Follow-Ups

1. Debug why synthetic `cmd_diag` Test A leaves `TRIS=0`/`los0=0` despite verified 53C810A DMA writes, so `verdict.json` passes the automated `px_3d_red` gate.
2. Clean up the harness's redundant `POST /api/v1/session/cpu-hdmi` and status calls (both logged `BAD_REQUEST`, while the session itself streamed `1280×720` output via `fes.video.session-display`).
3. Extend VF3 capture beyond 30s (attract-mode 3D fighters + Coin/Start input) and begin M5 audio (68K + SCSP).
