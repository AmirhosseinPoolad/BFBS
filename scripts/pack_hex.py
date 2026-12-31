#!/usr/bin/env python3
"""Pack test-vector .hex files: many values per line, no leading zeros.

Usage: scripts/pack_hex.py benchmarks/<name>/*.hex

$readmemh and $fscanf("%h") split at any whitespace, so the values that a testbench reads stay
the same. Lines with anything other than plain hex words (comments, @addresses, x/z digits,
opcode letters) are kept as they are. Run it after a vector generator.
"""
import re
import sys

WIDTH = 160
PLAIN = re.compile(r"[0-9a-fA-F_]+(\s+[0-9a-fA-F_]+)*")


def pack(text):
    out, line = [], ""
    for raw in text.splitlines():
        row = raw.strip()
        if row and not PLAIN.fullmatch(row):
            if line:
                out.append(line)
                line = ""
            out.append(raw.rstrip())
            continue
        for word in row.split():
            word = word.lstrip("0_") or "0"
            if line and len(line) + 1 + len(word) > WIDTH:
                out.append(line)
                line = ""
            line = f"{line} {word}" if line else word
    if line:
        out.append(line)
    return "\n".join(out) + "\n"


if __name__ == "__main__":
    for path in sys.argv[1:]:
        with open(path) as f:
            old = f.read()
        new = pack(old)
        if new != old:
            with open(path, "w") as f:
                f.write(new)
            print(f"{path}: {old.count(chr(10))} -> {new.count(chr(10))} lines, "
                  f"{len(old)} -> {len(new)} bytes")
