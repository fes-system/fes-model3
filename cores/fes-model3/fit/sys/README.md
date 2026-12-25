# Out-of-context Quartus Pro 26.3 fit for `model3_sys`

Measures combined Agilex 5 (`A5EB013BB23BE4SCS`) area and internal timing for
the full Milestone M3b Sega Model 3 Step 1.0 mainboard (`ppc603e` + `r3d_top` +
`m3_periph_top` + `m3_r3d_host` + `m3_bus` + arbiters + video scanout).

All ports except `clk` are constrained as `VIRTUAL_PIN ON`, and `clk` is
constrained to `10.000 ns` (`100.0 MHz`) with `derive_clock_uncertainty`
across all published corners.

Run under the shared FES Quartus Pro lease (never directly, never in `/tmp`):

```sh
cd /path/to/fes/sources/misteross
python3 scripts/quartus_jobs.py run --edition pro -- \
  /data/altera_pro/26.3/quartus/bin/quartus_sh --flow compile model3_sys
```

Gates:
- Area: `<= 36,000 / 46,800 ALMs`, `<= 100 M20K`, `<= 60 DSP`
- Timing: `>= 100.0 MHz` restricted Fmax, Setup/Hold/MPW slack `>= 0.000 ns`
  (`TNS = 0.000`, `0` failing endpoints) across all published corners.

Recorded runs live in [RESULTS.md](RESULTS.md).
