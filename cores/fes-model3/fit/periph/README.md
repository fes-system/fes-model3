# Out-of-context Quartus Pro 26.3 fit for `m3_periph_top`

Measures Agilex 5 (`A5EB013BB23BE4SCS`) area and internal timing for all
Milestone M3a Sega Model 3 Step 1.0 mainboard peripherals combined.

All ports except `clk` are constrained as `VIRTUAL_PIN ON`, and `clk` is
constrained to `10.000 ns` (`100.0 MHz`) with `derive_clock_uncertainty`
across all published corners.

Run under the shared FES Quartus Pro lease (never directly, never in `/tmp`):

```sh
cd /path/to/fes/sources/misteross
python3 scripts/quartus_jobs.py run --edition pro -- \
  /data/altera_pro/26.3/quartus/bin/quartus_sh --flow compile m3_periph_top
```

Gates:
- Area: `<= 3,500 ALMs`, `<= 8 M20K`
- Timing: `>= 100.0 MHz` restricted Fmax, Setup/Hold/MPW slack `>= 0.000 ns` across all published corners.

Recorded runs live in [RESULTS.md](RESULTS.md).
