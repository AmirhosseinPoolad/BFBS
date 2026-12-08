#!/usr/bin/env python3
"""Base matrix (3 x 6, all circulants present) for ldpc_minsum: shifts chosen at random for
Z = 1024 with no 4-cycles (s[a][j]-s[a][l]+s[b][l]-s[b][j] != 0 mod Z). Writes ldpc_shifts.vh
(a constant function) and shifts.txt."""
import random
Z = 1024; rnd = random.Random(42)
while True:
    s = [[rnd.randrange(Z) for _ in range(6)] for _ in range(3)]
    ok = all((s[a][j] - s[a][l] + s[b][l] - s[b][j]) % Z for a in range(3) for b in range(a+1, 3)
             for j in range(6) for l in range(j+1, 6))
    if ok: break
with open("ldpc_shifts.vh", "w") as f:
    f.write("    function integer shift(input integer i, input integer j);\n        case (i*6 + j)\n")
    for i in range(3):
        for j in range(6): f.write(f"            {i*6+j}: shift = {s[i][j]};\n")
    f.write("            default: shift = 0;\n        endcase\n    endfunction\n")
open("shifts.txt", "w").write("\n".join(" ".join(map(str, r)) for r in s) + "\n")
print(s)
