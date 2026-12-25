# Out-of-context Quartus Pro 26.3 fit for `r3d_top`

Measures Agilex 5 (`A5EB013BB23BE4SCS`) area and internal timing for the
standalone Sega Model 3 Step 1.0 Real3D renderer (`r3d_top`) with no board
pinout or assembler dependencies.

All ports except `clk` are constrained as `VIRTUAL_PIN ON`, and `clk` is
constrained to `10.000 ns` (`100.0 MHz`) with `derive_clock_uncertainty`
across all published corners.

Run under the shared FES Quartus Pro lease (never directly, never in `/tmp`):

```sh
cd /path/to/fes/sources/misteross
python3 scripts/quartus_jobs.py run --edition pro -- \
  /data/altera_pro/26.3/quartus/bin/quartus_sh --flow compile r3d_top
```

Gates:
- Area: `r3d_top` ≤ **20,000 ALMs**
- Timing: **≥ 100.0 MHz** restricted Fmax with `0` failing endpoints
  (Setup, Hold, and Minimum Pulse Width slack ≥ `0.000 ns`) across all
  published corners.

Recorded runs live in [RESULTS.md](RESULTS.md).
