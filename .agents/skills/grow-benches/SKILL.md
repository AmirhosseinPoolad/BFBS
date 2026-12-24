---
name: grow-benches
description: Add N new Verilog/SystemVerilog benchmarks to the BFBS suite, guided by Vendi-score diversity.
argument-hint: "[N]"
---

# Grow Benchmarks

Add `N` new benchmarks (`N` comes from the user's argument; default `50` if not specified).

Follow `AGENTS.md` strictly:
1. Run `python3 scripts/make_table.py` to check the current count and diversity.
2. Repeat the workflow in `AGENTS.md` to add `N` new benchmarks, keeping memory and compute usage in mind.
3. When all `N` new benchmarks are done, summarize the final diversity report and point to `BENCHMARKS.md`.
