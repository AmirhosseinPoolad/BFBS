---
name: grow-benches
description: Add N new Verilog/SystemVerilog benchmarks to the BFBS suite, guided by Vendi-score diversity.
argument-hint: "[N]"
---

# Grow Benchmarks

Add `N` new benchmarks (`N` comes from the user's argument; default `50` if not specified).

Follow `AGENTS.md` strictly:
1. Run `python3 scripts/make_table.py` to check the current count and diversity.
2. Add `N` new benchmarks using the workflow in `AGENTS.md`.
3. Summarize the final diversity report and point to `BENCHMARKS.md`.
