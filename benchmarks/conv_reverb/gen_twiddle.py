#!/usr/bin/env python3
"""Print the body of the twiddle ROM in conv_reverb.sv: index i (0..63) -> {-cos(a), -sin(a)},
a = pi*i/64, each as 18-bit signed Q1.17. The negated values fit the format exactly at i = 0 and 32."""
import math
q = lambda v: int(math.floor(v * 2**17 + 0.5)) & 0x3FFFF
for i in range(0, 64, 2):
    print("            " + " ".join(
        "6'd%02d: tw <= {18'h%05x, 18'h%05x};" % (j, q(-math.cos(math.pi*j/64)), q(-math.sin(math.pi*j/64)))
        for j in (i, i + 1)))
