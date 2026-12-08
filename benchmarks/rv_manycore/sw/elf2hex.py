#!/usr/bin/env python3
"""elf2hex.py prog.o out.hex : minimal static linker for one RV32 relocatable object.
Lays out all allocated sections from address 0 (.text first, _start must be at 0),
applies RISC-V relocations and writes a word-per-line hex image for $readmemh."""
import struct, sys

d = open(sys.argv[1], "rb").read()
assert d[:4] == b"\x7fELF" and d[4] == 1, "need ELF32"
shoff, = struct.unpack_from("<I", d, 0x20)
shentsize, shnum, shstrndx = struct.unpack_from("<HHH", d, 0x2E)
S = [struct.unpack_from("<IIIIIIIIII", d, shoff + i * shentsize) for i in range(shnum)]
def cstr(off): return d[off: d.index(b"\0", off)].decode()
sname = lambda i: cstr(S[shstrndx][4] + S[i][0])

# layout
order = sorted([i for i in range(shnum) if S[i][2] & 2 and S[i][5]],
               key=lambda i: (not sname(i).startswith(".text"), i))
base, addr = {}, 0
for i in order:
    al = max(S[i][8], 1); addr = (addr + al - 1) // al * al
    base[i] = addr; addr += S[i][5]
img = bytearray(addr + (-addr % 4))
for i in order:
    if S[i][1] != 8:  # not NOBITS
        img[base[i]: base[i] + S[i][5]] = d[S[i][4]: S[i][4] + S[i][5]]

# symbols
symtab = next(i for i in range(shnum) if S[i][1] == 2)
strtab = S[symtab][6]
syms = []
for k in range(S[symtab][5] // 16):
    nm, val, size, info, oth, shndx = struct.unpack_from("<IIIBBH", d, S[symtab][4] + 16 * k)
    n = cstr(S[strtab][4] + nm)
    if shndx in base: syms.append(base[shndx] + val)
    elif shndx == 0xFFF1: syms.append(val)       # SHN_ABS
    elif shndx == 0 and k: sys.exit(f"undefined symbol {n}")
    else: syms.append(0)

def rd(a): return struct.unpack_from("<I", img, a)[0]
def wr(a, v): struct.pack_into("<I", img, a, v & 0xFFFFFFFF)
def hi20(v): return (v + 0x800) >> 12 & 0xFFFFF
def put_i(a, v): wr(a, rd(a) & 0x000FFFFF | (v & 0xFFF) << 20)
def put_s(a, v): wr(a, rd(a) & 0x01FFF07F | (v & 0x1F) << 7 | (v >> 5 & 0x7F) << 25)
def put_u(a, v): wr(a, rd(a) & 0xFFF | hi20(v) << 12)
def put_b(a, v):
    wr(a, rd(a) & 0x01FFF07F | (v >> 11 & 1) << 7 | (v >> 1 & 0xF) << 8 | (v >> 5 & 0x3F) << 25 | (v >> 12 & 1) << 31)
def put_j(a, v):
    wr(a, rd(a) & 0xFFF | (v >> 12 & 0xFF) << 12 | (v >> 11 & 1) << 20 | (v >> 1 & 0x3FF) << 21 | (v >> 20 & 1) << 31)

pcrel_hi = {}
relocs = []
for i in range(shnum):
    if S[i][1] == 4 and S[i][7] in base:          # RELA for an allocated section
        tb = base[S[i][7]]
        for k in range(S[i][5] // 12):
            off, info, add = struct.unpack_from("<IIi", d, S[i][4] + 12 * k)
            relocs.append((tb + off, info & 0xFF, syms[info >> 8] + add))
for p, t, v in relocs:                           # first pass: remember PCREL_HI20 values
    if t == 23: pcrel_hi[p] = v - p
for p, t, v in relocs:
    if   t == 16: put_b(p, v - p)                       # BRANCH
    elif t == 17: put_j(p, v - p)                       # JAL
    elif t in (18, 19):                                 # CALL / CALL_PLT (auipc+jalr)
        put_u(p, v - p); put_i(p + 4, v - p)
    elif t == 23: put_u(p, v - p)                       # PCREL_HI20
    elif t == 24: put_i(p, pcrel_hi[v])                 # PCREL_LO12_I (v = addr of auipc)
    elif t == 25: put_s(p, pcrel_hi[v])                 # PCREL_LO12_S
    elif t == 26: put_u(p, v)                           # HI20
    elif t == 27: put_i(p, v)                           # LO12_I
    elif t == 28: put_s(p, v)                           # LO12_S
    elif t == 1:  wr(p, v)                              # R_RISCV_32
    elif t in (51, 57, 34, 35, 36, 37, 38, 39): pass    # RELAX/ALIGN/ADD/SUB pairs unused w/o relax
    else: sys.exit(f"unsupported relocation type {t} at {p:#x}")
with open(sys.argv[2], "w") as f:
    for i in range(0, len(img), 4): f.write("%08x\n" % rd(i))
print(f"{len(img)} bytes, {len(relocs)} relocations, sections: " +
      ", ".join(f"{sname(i)}@{base[i]:#x}" for i in order))
