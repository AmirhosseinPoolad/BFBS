#!/usr/bin/env python3
"""Writes tfhe_tw.vh: factors of the negacyclic transforms modulo Q, psi^(+-r) with r = k with its ten bits reversed, as centred
26-bit words, word k at bit 26 k."""
Q = 2**26 - 2**12 + 1
PSI = next(r for r in (pow(g, (Q - 1) // 2048, Q) for g in range(2, 100)) if pow(r, 1024, Q) == Q - 1)


def reverse(k):
    return int(f"{k:010b}"[::-1], 2)


def centred(x):
    return (x + Q // 2) % Q - Q // 2


if __name__ == "__main__":
    with open("tfhe_tw.vh", "w") as f:
        f.write(f"// written by gen_tw.py; psi = {PSI}\n")
        for name, sign in (("ZF", 1), ("ZI", -1)):
            v = 0
            for k in range(1024):
                v |= (centred(pow(PSI, sign * reverse(k) % 2048, Q)) % 2**26) << (26 * k)
            digits = f"{v:06656x}"
            f.write(f"localparam logic [26623:0] {name} = {{\n")
            f.write(",\n".join(f"    128'h{digits[i:i+32]}" for i in range(0, 6656, 32)))
            f.write("};\n")
