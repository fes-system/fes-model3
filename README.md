# fes-model3

A from-scratch Sega Model 3 core for [FES](https://github.com/fes-system/fes).
It is not a fork or a port.

Step 1.0 comes first (the PowerPC 603e board: Virtua Fighter 3, Virtua Fighter 3
Team Battle, Get Bass / Sega Bass Fishing). Later steppings follow.

Design study and a complete standalone PowerPC 603e core (integer, IEEE FP64 FPU,
MMU, 16 KiB 4-way I/D caches, and MPC603EUM exceptions) closed with an
out-of-context Quartus Pro 26.3 Agilex 5 fit (`8,617.0` ALMs, `113.07` MHz min
restricted Fmax). No full-system bitstream yet.

| Directory | Contents |
| --- | --- |
| `cores/fes-model3/docs` | The design study |
| `cores/fes-model3/rtl/ppc603e` | Standalone PowerPC 603e core |
| `cores/fes-model3/sim/ppc603e` | Simulations for the PowerPC 603e core |
| `cores/fes-model3/fit/ppc603e` | Out-of-context Quartus Pro 26.3 fit flow and results |

This is a native core family repository. Its layout, its `fes/core.toml`
contract and how fes builds it are described in
[native core family repositories](https://github.com/fes-system/fes/blob/main/docs/native-core-repos.md).
`fes/core.toml`, `fes/core.mk` and the CI workflow are added with the first core
package recipe, because the contract needs at least one core, recipe and
simulation.

Model 3 ROM sets are not part of this repository and must not be committed to
it.

## Licence

GPL-3.0-or-later, the same as fes. See [LICENSE](LICENSE).
