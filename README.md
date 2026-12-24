# fes-model3

A from-scratch Sega Model 3 core for [FES](https://github.com/fes-system/fes).
It is not a fork or a port.

Step 1.0 comes first (the PowerPC 603e board: Virtua Fighter 3, Virtua Fighter 3
Team Battle, Get Bass / Sega Bass Fishing). Later steppings follow.

Design study only. No RTL, no simulation, no bitstream.

| Directory | Contents |
| --- | --- |
| `cores/fes-model3/docs` | The design study |

This is a native core family repository. Its layout, its `fes/core.toml`
contract and how fes builds it are described in
[native core family repositories](https://github.com/fes-system/fes/blob/main/docs/native-core-repos.md).
`fes/core.toml`, `fes/core.mk` and the CI workflow are added with the first RTL
and simulation, because the contract needs at least one core, recipe and
simulation.

Model 3 ROM sets are not part of this repository and must not be committed to
it.

## Licence

GPL-3.0-or-later, the same as fes. See [LICENSE](LICENSE).
