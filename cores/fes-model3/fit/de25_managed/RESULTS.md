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

Zero FES runtime, OS, or kernel edits were required: `fes.model3` was admitted directly under `de25-linux-computer-v1` with `fes.capture.de25-native 1.0`. All three runs restored cleanly (`restore_verified: true`, `boot_id_changed: false`, attempt 1).

| Field | Round 1 (`TRWU8J8G` / `de25-j8g`) | Round 2 (`TRWU8CBL` / `de25-cbl`) | Round 3 (`TRWU8J8G` / `de25-j8g`) |
| --- | --- | --- | --- |
| Tested commit (`head` / `live_head`) | `4e287878151bc95279da6fb5f209e61f95de7f68` | `499bf5477f806a8466abf0abde379693532b7655` | `784a279200a01f140d3ce4daf50120aa1de86c80` |
| `dirty` / `head_match` | `false` / `true` | `false` / `true` | `false` / `true` |
| `m3_kit_loader` SHA-256 | `e6a139e36b09a92b8da7d9869d1f6e0a39a7ca56fa8fcbaaff5dc8a32672d9a2` | `9e47b3957e5b599d9309bdb588283b2d92d9d7de61e9e0b49875aaec2e56d5be` | `6f3bd32b0974a1b82845c20f367b2ec0f6dd8ef1baf8cf68753afddea9b8395a` |
| Window (`+02:00`) | `2026-12-25T12:50:27` → `12:51:28` | `2026-12-25T13:19:36` → `13:20:58` | `2026-12-25T13:51:53` → `13:54:42` |
| `restore_verified` | `true` (attempt 1) | `true` (attempt 1) | `true` (attempt 1) |
| Harness `verdict.json` | `FAIL` (Test A `px_3d_red == 0` gate) | `FAIL` (Test A `px_3d_red == 0` gate) | **`PASS`** |

### Test A — Synthetic Bring-Up (`diag`)

- Rounds 1 & 2 failed the `px_3d_red` gate (`TRIS=0`, `los0=0`) because `m3_tilegen.sv` resets `pp_line = 0` and Bank B latency allowed an early `ping_pong_flip` at active line `0` before `cmd_diag` wrote `pp_line = 260`, followed by a second flip wiping `cmd_flush_seen` / `tg_draw_frame_seen`.
- **Round 3 fix (`784a279`):** Program `pp_line = 260` before `mask_loop`/`nt2_loop`, synchronize to `wait_vbl0` before issuing `draw_frame` + `cmd_flush`, and poll the sentinel for up to 3s.
- **Round 3 PASS on `TRWU8J8G`:** `SENTINEL=0xBEBAFECA`, `los0=0x3E800084`, `px_fg_magenta=1024`, **`px_3d_red=37504`**, `px_bg_blue=151936` (`496×384 = 190,464` exact), `frames=45`, `CAP_DROPPED=0`, `axi_fault=0`, `checkstop=0`.
  - `DIAG_BRAM`: `scsi_cnt=0x01000000`, `dstat=0x84000000`, `vbl_cnt=0x4F000000`, `los0=0x3E800084`
  - `DIAG_R3D`: `vp=[0x00000000 0x01000000 0x00000100]`, `cn0=0x00000012`, `mat0=0x00000000`, `poly=[0x80000000 0x00000056]`, `vrom=[0x00001010 0x01E00000]`

### Test B — Real Virtua Fighter 3 (`vf3.zip`, Bank B ROMs)

- Bank B streaming throughput (`M3H1` LWH2F cursor bridge, 168 MiB total, all readbacks OK):
  - `fixed_crom.bin` (8 MiB → `0x00800000`): `9.69` / `9.57` / `11.19 MB/s`
  - `vrom.bin` (32 MiB → `0x04000000`): `11.19` / `11.16` / `11.15 MB/s`
  - `banked_crom.bin` (2×64 MiB → `0x08000000`, `0x0C000000`): `10.15` & `11.15` / `11.19` & `11.19` / `11.15` & `11.19 MB/s`
- **Round 1 (10s, J8G):** exited ~9s power-on delay loop, hit live IRQ (`ST=0x13`), reached `PC=0x0001E930`, retired `188,129,868` instructions, `244` `FVC1` frames, `CAP_DROPPED=0`, `axi_fault=0`, `checkstop=0`.
- **Round 2 (30s, CBL):** rendered `WARNING` (`t=12s`/`18s`) → `SEGA™ Presents` + `Credit 0/2` (`t=24s`) → `Insert Coin(s)` (`t=30s`), `RETIRE=548,958,144`, `TRIS=104 -> 131`, `PX=4 -> 182`, `413` `FVC1` frames, `CAP_DROPPED=0`, `axi_fault=0`, `checkstop=0`.
- **Round 3 (~115s attract + input injection, J8G):**
  - `t=15s`: Japan `WARNING` (`RETIRE=275,267,741`, `FRAMES=281`, `TRIS=104`, `PX=44`).
  - `t=45s`: `SEGA™ Presents` + `Credit 0/2` (`RETIRE=724,136,450`, `FRAMES=544`, `PX=552,719`, `TC_HIT=548,550`).
  - `t=60s` / `t=75s`: live 3D attract-mode scene with skybox clouds, dithered translucency, `Insert Coin(s)`, `© SEGA 1993, 1996` (`RETIRE=984,032,643`, `FRAMES=725`, `TRIS=158`, `PX=2,102,080`).
  - `pulse coin1` ×2: advanced to `Credits 2/2` (`RETIRE=1,026,875,063`, `FRAMES=759`, `PX=2,348,484`, `TC_HIT=563,295`).
  - `pulse start1`: entered **`SELECT A CHARACTER 18`** with all 12 crisp fighter portraits, `1P` cursor, and `Name : Akira Yuki` / `Hakkyoku-Ken` bio (`RETIRE=1,206,629,283`, `FRAMES=837`, `PX=2,396,069`).
  - `pulse p1_p` + `start1`: locked in **`AKIRA`**; when the select timer reached `00` to enter the 3D match, VF3 jumped to its own board-LED error blinker (`0xFFF00000..0xFFF0005C`, `mftb` loop) while continuing to retire instructions and output frames (`RETIRE=1,318,319,731`, `FRAMES=1,039`, `PX=2,397,860`, `CAP_DROPPED=0`, `axi_fault=0`, `checkstop=0`).
  - End-of-run Bank B diagnostic words: `0x014F8000=0x00200020`, `0x01500000=0x00008000`, `0x02400000=0x00000318`, `0x02400004=0x00800038`, `0x02000400=0x00000000`.

## Known Follow-Ups

1. **Real3D 3D geometry/projection distortion:** VF3 attract scenes (`t=60s`/`75s`, `coin`) render clean skybox clouds, textures, and dithered translucency, but triangles are distorted/stretched and Akira's 3D portrait box on Character Select is empty.
2. **VF3 match-start ROM LED-blinker loop (`0xFFF00000..0xFFF0005C`):** Diagnose why VF3 jumps to its own LED error blinker (`0xF010001C`, `mftb` loop) when the Character Select timer reaches `00` to start the 3D match.
3. **`POST /api/v1/session/cpu-hdmi` returns `BUSY`:** On non-dev launches, the endpoint reported `another launch or stop transition is running`, while `fes.video.session-display` streamed `1280×720` display output automatically (`vf3-display-game2.png`).
4. **M5 audio:** MC68000 @ `11.2896 MHz` (consuming the upcoming shared cycle-accurate 68000 repo) + dual YMF292-F SCSP.
