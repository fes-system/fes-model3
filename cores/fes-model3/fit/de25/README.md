# DE25-Nano Full-Chip Fit (`de25nano_model3`)

Builds a full-chip Terasic DE25-Nano (`A5EB013BB23BE4SCS`) Quartus Pro 26.3 bitstream instantiating:
- `m3_de25_system` (PPC 603e + Real3D Step 1.0 + M3a peripherals + M3b bus + Bank B AXI4 bridge + native FES `FVC1` CPU-HDMI capture writer + Avalon-MM loader)
- Real `emif_lpddr4b` LPDDR4 Bank B controller + `axil_driver_calibration`
- `EMIF_Qsys_iopll_0` retargeted from 50 MHz to 100 MHz single fabric clock
- `agilex_reset_release` + `fes_de25_top_reset`
- `altera_jtag_avalon_master` loader bridge (`boot_de25.tcl`)
- Virtual-pin 128-bit Avalon-MM `FVC1` capture master (`cap_avm_*`) and HDMI raster beacon (`beacon_*`), ready to attach directly to `fes_de25_hps_window_capture` and `fes_de25_min_scanout` in the Option 2 managed DE25 shell (M4b)

## Usage

```sh
python3 build_de25.py build \
  --output /path/to/work/project \
  --vendor-archive /path/to/DE25-Nano_revB_v.1.0.0_ResourcePackage.zip \
  --quartus-root /path/to/quartus
```

Or pass `FES_DE25_VENDOR_ARCHIVE` and `QUARTUS_ROOTDIR` in the environment.
Run via `quartus_jobs.py run --edition pro` on a listed Quartus host pool.
