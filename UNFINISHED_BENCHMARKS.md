# Unfinished benchmarks: state and next steps

State of 2026-12-31. Work on these 19 designs is paused. This branch starts from
`completed_benchmarks` (PR #258) and only adds the design folders and this file. None of the 19 is accepted
for the suite yet, and `README.md`, `BENCHMARKS.md` and `benchmarks.csv` do not list them.

Goal: 150 additions in all. 69 are in PR #258, these 19 are next, 62 more are planned (each has an open
issue). New work goes into separate PRs of about 20 designs.

## What is done

Every design has RTL, a self-checking testbench, `meta.json` and a synthesis result (`results.json`).
"Atoms" is from that result. `"verified": true` means that an earlier simulation passed, not that the review is
finished.

| Design | Issue | Atoms | State | Next step |
|---|---|---|---|---|
| `hdr_tonemap` | #116 | 18,878 | reviewed, two small findings | write the products at lines 492 and 578 of the RTL in signed form, remove `exact_only` in `gen_vectors.py:146`, simulate, synthesize, review again |
| `heston_mc` | #104 | 134,185 | testbench, fault tests and synthesis done; last extended run was open | check that run (`LARGE=1`), update the notes, first review |
| `tfhe_pbs` | #153 | 2,578,144 | fault tests were still running | settle faults that pass unnoticed; give the faults `la` and `ki` start values, they are caught on unknown values only; first review |
| `ddr_frfcfs` | #117 | 28,967 | reviewed twice; the new testbench passes and synthesis is current | shorten the default simulation to under 5 minutes, repeat the fault tests, rewrite the notes in `meta.json` (still the old text), review again |
| `gnn_accel` | #103 | 632,987 | reviewed three times | decide between 16 and 8 processing elements; shorten the default simulation (over an hour now); close testbench gaps; review again |
| `rvv_core` | #102 | 988,996 | reviewed twice, no fault found in the RTL in round 2 | add a short default run that covers every instruction form, the default size, reset, and an illegal instruction; keep the full suite as an option; review again |
| `volume_render` | #147 | 309,127 | round 1 findings fixed | second review |
| `sph_fluid` | #107 | 2,263,623 | not reviewed | write the unsigned products (line 108) in signed form or use the fixed frontend (below), synthesize, review |
| `air_quality` | #150 | 1,044,396 | not reviewed | check against the rules, review |
| `sar_rda` | #65 | 129,582 | not reviewed | same |
| `lattice_qcd` | #106 | 3,180,900 | not reviewed | same |
| `bch_flash` | #127 | 48,676 | not reviewed | same |
| `ray_tri` | #62 | 3,738,219 | not reviewed | same; 128 equal units, so check it against the rule on replication |
| `logic_emulator` | #143 | 594,238 | not reviewed | same; the default run takes about 85 minutes and must become short |
| `turbo_dec` | #54 | 122,566 | not reviewed | same |
| `grid_inverter` | #109 | 7,616 | not reviewed | same; the full run takes about 34 minutes |
| `flash_ftl` | #119 | 43,232 | not reviewed | same |
| `triangle_count` | #139 | 166,525 | not reviewed | same |
| `usb_fs_device` | #70 | 1,602 | not reviewed | same; the full run takes about 23 minutes |

## Finishing a design

1. Check it against the quality rules in `AGENTS.md`: a real algorithm or protocol, sizes that fit a real FPGA,
   no pointless copies, a domain from the existing list.
2. The default `scripts/sim.sh <name>` should finish in about 5 minutes and must stay below 10. It has to cover
   every documented feature and the default size. Longer runs stay available as an option.
3. Compare with an independent reference, then break the RTL on purpose, one line at a time. The testbench must
   notice every change that alters the behaviour.
4. Run `scripts/pack_hex.py` on the vector files after every generator run. The files here are already packed; their
   values were compared with the originals, the simulations were not repeated.
5. Run `scripts/synth.sh <name>` on the final RTL.
6. Independent review by someone who did not write the design.
7. Run `scripts/make_table.py`, commit, and add `Closes #<issue>` to the PR.

## Known tool fault

yosys-slang before 64b44616 (2026-01-02) drops the top bit of unsigned products such as `a * b`. Simulation is
not affected, but the netlist and `results.json` can be. Use a fixed version for all `.sv` designs, and synthesize
these 19 again with it; their results here still come from the old version.

## Order

1. `volume_render`, `hdr_tonemap`, `heston_mc`: closest to done.
2. `tfhe_pbs`, `ddr_frfcfs`, `rvv_core`, `gnn_accel`.
3. The designs that were never reviewed, small ones first.
4. A pilot of 6 new designs from the planned list, then the rest.
