---
name: grow-benches
description: Grow the BFBS Verilog/SystemVerilog benchmark suite to a target count N, one diversity-guided benchmark per stage.
---

# Grow Benchmarks

Target `N` comes from the user's argument (default `50` if not specified).

Follow the workflow in `AGENTS.md` exactly:
1. Run `python3 scripts/make_table.py` to see the current count and diversity. If the count is
   already >= N, report that and stop.
2. Repeat until the suite has N benchmarks. In each stage, pick the benchmark with the largest
   predicted Vendi-score gain (`scripts/diversity.py --suggest` / `--candidate`). Then write the RTL,
   write a testbench when practical (`scripts/sim.sh`), write `meta.json` with the next free
   `index`, run `scripts/synth.sh` (fix the RTL and rerun only if synthesis fails), and run
   `python3 scripts/make_table.py` again. The prediction only guides which design to pick: once
   chosen, implement it and add its measured result to the table, even if it lands away from the
   predicted profile or gain.
3. Go strictly one benchmark at a time. Finish each stage completely (RTL, sim, synthesis, table)
   before starting the next.
4. Don't stop early. When all N are done, give a summary of the final diversity report and point
   to `BENCHMARKS.md`.

The work is resumable: existing `benchmarks/*/meta.json` files count toward N, so re-running
this skill continues where it left off.
