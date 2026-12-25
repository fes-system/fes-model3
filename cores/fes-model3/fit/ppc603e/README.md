# Out-of-context Quartus Pro 26.3 fit for `ppc603e`

Measures Agilex 5 (`A5EB013BB23BE4SCS`) area and internal timing for the
standalone PowerPC 603e core with no board pinout or assembler stage.
`ppc603e_ooc_top.sv` registers every core input and output once, and all ports
except `clk` are constrained as `VIRTUAL_PIN ON`.

Run under the shared FES Quartus Pro lease (never directly, never in `/tmp`):

```sh
cd /path/to/fes/sources/misteross
python3 scripts/quartus_jobs.py run --edition pro --label ppc603e-ooc --cap-minutes 120 -- \
  python3 /path/to/fes-model3/cores/fes-model3/fit/ppc603e/fit.py \
  --quartus-root /data/altera_pro/26.3 \
  --clock-mhz 100 \
  --out /path/to/fit-runs/<stamp>-<sha7>-100
```

Gates:
- Area: `u_cpu` ≤ **9,000 ALMs** (integer + FPU + MMU + caches).
- Timing: all published corners pass at **66.67 MHz** (hard gate); **100 MHz** is the target.

Recorded runs live in [RESULTS.md](RESULTS.md).
