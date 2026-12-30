#!/usr/bin/env python3
"""Scripts for tb_nat_firewall.sv: in_<name>.hex (commands) and out_<name>.hex (frames that must come out).

The model keeps the sessions in a dictionary per set and builds every translated frame from its fields, with checksums
computed over the whole packet.

Command, 80 bits: op[79:72] and
  01 register write   addr[39:32] data[31:0]
  02 beat             last[71] dir[70] empty[69:67] data[63:0]
  03 drain            beats that must have come out so far [31:0]
  04 ticks            number [15:0]
  05 register check   addr[39:32] data[31:0]; two clocks each
  06 wait for a sweep of the table
  07 speed test       [0]: 1 from here on no gaps and no stalls, and in_ready must stay high; 0 end
  08 tick now, without draining
  0a block the output until the input has been blocked for 64 clocks; frames follow without gaps
  0b reset for one clock  after [15:0] clocks and, unless [19] is set, in clock [18:16] of a lookup, with [21] one that
                      has a packet; [20]: a beat is offered meanwhile; [63:32] beats that would have come out so far, had there been no reset
  09 mark             start of the part that is repeated after each reset
  ff end              number of commands before it [31:0]
Output, 72 bits: last[71] dir[70] empty[69:67] data[63:0]; the last line is all ones above the number of lines before it.
"""
import random
import struct

TCP, UDP, ICMP = 6, 17, 1
FIN, SYN, RST, ACK = 1, 2, 4, 16
CODE = {TCP: 1, UDP: 2, ICMP: 3}
KEY = 0x6D5A56DA255B0EC24167253D43A38FB0D0CA2BCBAE7B30B477CB2DA38030F20C6A42B73BBEAC01FA


def toeplitz(data, bits, key=KEY, kbits=320, out=32):
    h = 0
    for i in range(bits):
        if data >> (bits - 1 - i) & 1:
            h ^= key >> (kbits - out - i) & ((1 << out) - 1)
    return h


def ip(s):
    a, b, c, d = map(int, s.split("."))
    return a << 24 | b << 16 | c << 8 | d


# published check values of receive side scaling
for s, sp, d, dp, h in (("66.9.149.187", 2794, "161.142.100.80", 1766, 0x51CCC178),
                        ("199.92.111.2", 14230, "65.69.140.83", 4739, 0xC626B0EA),
                        ("24.19.198.95", 12898, "12.22.207.184", 38024, 0x5C2B394A)):
    assert toeplitz(ip(s) << 64 | ip(d) << 32 | sp << 16 | dp, 96) == h


def ones(b):
    if len(b) % 2:
        b += b"\0"
    s = sum(struct.unpack("!%dH" % (len(b) // 2), b))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return s


class Pkt:
    """An IPv4 packet; bad = what is added to the right L4 checksum, nocsum = UDP without checksum."""

    def __init__(self, src, dst, proto, sport, dport, data=b"", flags=0, bad=0, nocsum=False, seq=0, itype=8, pad=0, tos=0, ident=0, mac=b"\2" * 12):
        self.__dict__.update({k: v for k, v in locals().items() if k != "self"})

    def frame(self, **edit):
        src, dst = self.src, self.dst
        if self.proto == TCP:
            l4 = struct.pack("!HHIIBBHHH", self.sport, self.dport, self.seq, self.seq ^ 0x55AA1234, edit.get("doff", 5) << 4, self.flags, 4096, 0, 0) + self.data
            at = 16
        elif self.proto == UDP:
            l4 = struct.pack("!HHHH", self.sport, self.dport, 8 + len(self.data), 0) + self.data
            at = 6
        elif self.proto == ICMP:
            l4 = struct.pack("!BBHHH", self.itype, 0, 0, self.sport or self.dport, self.seq & 0xFFFF) + self.data
            at = 2
        else:
            l4, at = self.data, None
        pseudo = b"" if self.proto == ICMP else struct.pack("!IIBBH", src, dst, 0, self.proto, len(l4))
        if at is not None and not self.nocsum:
            c = ((0xFFFF - ones(pseudo + l4)) + self.bad) % 0xFFFF
            if self.proto == UDP and c == 0:
                c = 0xFFFF
            l4 = l4[:at] + struct.pack("!H", c) + l4[at + 2:]
        opt = edit.get("opt", b"")
        vihl = edit.get("vihl", 0x45 + len(opt) // 4)
        total = edit.get("total", 20 + len(opt) + len(l4))
        h = struct.pack("!BBHHHBBHII", vihl, self.tos, total, self.ident, edit.get("frag", 0x4000), 64, self.proto, 0, src, dst) + opt
        c = (0xFFFF - ones(h)) ^ edit.get("csum", 0)
        h = h[:10] + struct.pack("!H", c) + h[12:]
        f = self.mac + struct.pack("!H", edit.get("type", 0x0800)) + h + l4 + bytes(self.pad)
        return f[:edit["cut"]] if "cut" in edit else f


REASONS = ["out", "in", "arp", "malformed", "unsupported", "address", "rule", "no session", "full"]


class Script:
    def __init__(self, name, lset, seed):
        self.name, self.lset, self.rng = name, lset, random.Random(seed)
        self.cmds, self.outs = [], []
        self.li = lset + 2
        self.pool = 1 << max(0, self.li - 15)
        self.clear()
        self.seen = {}

    def clear(self):
        """State after a reset."""
        self.now = 0
        self.sets = {}
        self.cnt = [0] * 9
        self.checks = 1 << 30
        self.opened = 0
        self.rules = [dict(v=0) for _ in range(16)]
        self.arp = self.permit = 0
        self.pub = self.net = self.mask = 0
        self.tmo = [7440, 240, 300, 60]
        self.key = KEY >> 192

    def reset(self, after=0, slot=None, offer=0, packet=0):
        """What is under way is lost."""
        self.cmd(11, len(self.outs) << 32 | packet << 21 | offer << 20 | (8 if slot is None else slot) << 16 | after)
        self.clear()

    def cmd(self, op, v):
        self.cmds.append(op << 72 | v)

    # ---- registers ----
    def write(self, addr, v):
        self.drain()
        self.cmd(1, addr << 32 | v)

    def setup(self, pub, net, mask, permit=1, arp=1):
        self.pub, self.net, self.mask, self.permit, self.arp = pub, net, mask, permit, arp
        for a, v in enumerate((arp << 1 | permit, pub, net, mask)):
            self.write(a, v)

    def timeouts(self, *t):
        self.tmo = list(t)
        for i, v in enumerate(t):
            self.write(4 + i, v)

    def hashkey(self, k):
        self.key = k
        for i in range(4):
            self.write(8 + i, k >> (96 - 32 * i) & 0xFFFFFFFF)

    def rule(self, i, permit=1, src=0, smask=0, dst=0, dmask=0, lo=0, hi=65535, proto=None, v=1):
        self.rules[i] = dict(v=v, permit=permit, src=src, smask=smask, dst=dst, dmask=dmask, lo=lo, hi=hi, proto=proto)
        base = 0x40 + 8 * i
        for a, x in enumerate((src, smask, dst, dmask, hi << 16 | lo, v << 4 | permit << 3 | (proto is None) << 2 | CODE.get(proto, 0))):
            self.write(base + a, x)

    def drain(self):
        c = 3 << 72 | len(self.outs)
        if not self.cmds or self.cmds[-1] >> 72 == 2 or self.cmds[-1] >> 72 == 8:
            self.cmds.append(c)

    def ticks(self, n):
        self.drain()
        self.cmd(4, n)
        self.now += n

    def check(self):
        """All counters, after a sweep, so that everything that has ended is out of the table. The large tables
        have a budget of checks, since a sweep takes long there."""
        if self.checks == 0:
            return
        self.checks -= 1
        self.drain()
        self.cmd(6, 0)
        for s in self.sets.values():
            for w in range(4):
                if s[w] and not self.live(s[w]):
                    s[w] = None
        active = sum(x is not None for s in self.sets.values() for x in s)
        for i, v in enumerate(self.cnt + [self.opened, self.opened - active, active, 0]):
            self.cmd(5, (0xC0 + i) << 32 | v)

    def check_now(self, table=False):
        """The counters that don't depend on how far the sweep has come: all but ended sessions and sessions in the table.
        These two as well with table: every session that has ended must have been met by a packet for its set."""
        self.drain()
        for i, v in enumerate(self.cnt + [self.opened]):
            self.cmd(5, (0xC0 + i) << 32 | v)
        if table:
            there = [x for s in self.sets.values() for x in s if x]
            assert all(self.live(x) for x in there)
            self.cmd(5, 0xCA << 32 | self.opened - len(there))
            self.cmd(5, 0xCB << 32 | len(there))
        self.clearing(0)

    def clearing(self, v):
        """Register cc: the table is being cleared, for 2^LSET clocks after a reset. A read takes two clocks."""
        self.cmd(5, 0xCC << 32 | v)

    def visit(self, n):
        """The lookup of a packet clears what has ended in its set."""
        ways = self.sets.setdefault(n, [None] * 4)
        for w in range(4):
            if ways[w] and not self.live(ways[w]):
                ways[w] = None
        return ways

    # ---- model ----
    def live(self, s):
        if s["proto"] == TCP:
            t = self.tmo[0 if s["replied"] and not s["closed"] else 1]
        else:
            t = self.tmo[2 if s["proto"] == UDP else 3]
        return self.now - s["last"] <= t

    def permitted(self, p):
        for r in self.rules:
            if r["v"] and (p.src ^ r["src"]) & r["smask"] == 0 and (p.dst ^ r["dst"]) & r["dmask"] == 0 and \
               r["proto"] in (None, p.proto) and (p.proto == ICMP or r["lo"] <= p.dport <= r["hi"]):
                return r["permit"]
        return self.permit

    def hash(self, src, dst, sport, dport, proto):
        d = src << 66 | dst << 34 | sport << 18 | dport << 2 | CODE[proto]
        return toeplitz(d, 98, self.key, 128, 16) & ((1 << self.lset) - 1)

    def judge(self, p, dir):
        """Result of a well-formed packet and the packet that leaves."""
        inside = lambda a: (a ^ self.net) & self.mask == 0
        public = lambda a: self.pub <= a < self.pub + self.pool
        if (inside(p.src) or not public(p.dst)) if dir else (not inside(p.src) or public(p.dst)):
            return "address", None
        fl = p.flags if p.proto == TCP else 0
        if dir == 0:
            sport, dport = p.sport, 0 if p.proto == ICMP else p.dport
            n = self.hash(p.src, p.dst, sport, dport, p.proto)
            ways = self.visit(n)
            hit = [w for w in range(4) if ways[w] and self.live(ways[w]) and
                   ways[w]["id"] == (p.proto, p.src, sport, p.dst, dport)]
            syn = fl & (SYN | ACK | FIN | RST) == SYN
            if not hit:
                if not self.permitted(p):
                    return "rule", None
                if p.proto == TCP and not syn:
                    return "no session", None
                free = [w for w in range(4) if not (ways[w] and self.live(ways[w]))]
                if not free:
                    return "full", None
                hit = free[:1]
                ways[hit[0]] = dict(id=(p.proto, p.src, sport, p.dst, dport), proto=p.proto, replied=0, fins=set(), closed=0)
                self.opened += 1
            w = hit[0]
            s = ways[w]
            if s["closed"] and syn:
                s.update(replied=0, fins=set(), closed=0)
            place = n * 4 + w
            new = dict(src=self.pub + (place >> 15), sport=32768 + place % 32768)
        else:
            port = p.dport
            place = (p.dst - self.pub) * 32768 + port - 32768
            if port < 32768 or place >= 1 << self.li:
                return "no session", None
            n, w = place >> 2, place & 3
            s = self.visit(n)[w]
            rport = 0 if p.proto == ICMP else p.sport
            if not s or not self.live(s) or (s["proto"], s["id"][3], s["id"][4]) != (p.proto, p.src, rport):
                return "no session", None
            s["replied"] = 1
            new = dict(dst=s["id"][1], dport=s["id"][2])
        if fl & FIN:
            s["fins"].add(dir)
        if fl & RST or len(s["fins"]) == 2:
            s["closed"] = 1
        s["last"] = self.now
        q = dict(p.__dict__)
        q.update(new)
        return ("in" if dir else "out"), Pkt(**q)

    # ---- frames ----
    def beats(self, f, junk=True):
        f += bytes(self.rng.getrandbits(8) if junk else 0 for _ in range(-len(f) % 8))
        return [int.from_bytes(f[i:i + 8], "big") for i in range(0, len(f), 8)]

    def raw(self, f, dir, res, out=None):
        """A frame in, the expected result, and the frame out."""
        self.cnt[REASONS.index(res)] += 1
        self.seen[(res, dir)] = self.seen.get((res, dir), 0) + 1
        b = self.beats(f)
        for i, x in enumerate(b):
            last = i == len(b) - 1
            self.cmd(2, last << 71 | dir << 70 | (-len(f) % 8 if last else 0) << 67 | x)
        if out is not None:
            assert len(out) == len(f)
            b = self.beats(out, False)
            for i, x in enumerate(b):
                last = i == len(b) - 1
                self.outs.append(last << 71 | dir << 70 | (-len(out) % 8 if last else 0) << 67 | x)

    def send(self, p, dir, want=None):
        res, q = self.judge(p, dir)
        assert want is None or res == want, (res, want)
        self.raw(p.frame(), dir, res, q.frame() if q else None)
        return q

    def reply(self, q, flags=ACK, data=b"", **kw):
        """The packet that answers the translated packet q."""
        r = Pkt(q.dst, q.src, q.proto, q.dport if q.proto != ICMP else 0, q.sport, data, flags, itype=0, **kw)
        return r

    def write_files(self):
        self.drain()
        with open("in_%s.hex" % self.name, "w") as f:
            f.write("".join("%020x\n" % c for c in self.cmds) + "%020x\n" % (0xFF << 72 | len(self.cmds)))
        with open("out_%s.hex" % self.name, "w") as f:
            f.write("".join("%018x\n" % c for c in self.outs) + "%018x\n" % (((1 << 40) - 1) << 32 | len(self.outs)))
        print(self.name, len(self.cmds), len(self.outs), self.seen)


NET, MASK = ip("10.1.0.0"), ip("255.255.0.0")


def handshake(s, a, sp, b, dp):
    q = s.send(Pkt(a, b, TCP, sp, dp, flags=SYN, seq=sp * 7), 0, "out")
    s.send(s.reply(q, SYN | ACK), 1, "in")
    return s.send(Pkt(a, b, TCP, sp, dp, flags=ACK, data=b"GET /"), 0, "out")


def sessions(s, rng, base):
    """Life of single sessions, with the timeouts met exactly."""
    a, b = NET | base, ip("198.51.100.7")
    est, trans, udp, icmp = s.tmo
    # established, idle for the timeout and one tick more
    q = handshake(s, a, 4001, b, 80)
    s.ticks(est)
    s.send(s.reply(q, data=b"abc"), 1, "in")
    s.ticks(est)
    s.send(Pkt(a, b, TCP, 4001, 80, flags=ACK), 0, "out")
    s.ticks(est + 1)
    s.send(s.reply(q), 1, "no session")
    s.send(Pkt(a, b, TCP, 4001, 80, flags=ACK), 0, "no session")
    s.check()
    # not answered
    q = s.send(Pkt(a, b, TCP, 4002, 80, flags=SYN), 0, "out")
    s.ticks(trans)
    s.send(Pkt(a, b, TCP, 4002, 80, flags=SYN), 0, "out")
    s.ticks(trans + 1)
    s.send(s.reply(q, SYN | ACK), 1, "no session")
    # FIN from one side only keeps the long timeout, from both sides the short one
    for first in (0, 1):
        q = handshake(s, a, 4003 + first, b, 443)
        fin = [lambda: s.send(Pkt(a, b, TCP, 4003 + first, 443, flags=FIN | ACK), 0, "out"), lambda: s.send(s.reply(q, FIN | ACK), 1, "in")]
        fin[first]()
        fin[first]()
        s.ticks(trans + 1)
        s.send(s.reply(q, data=b"xyz"), 1, "in")
        fin[1 - first]()
        s.ticks(trans)
        s.send(s.reply(q), 1, "in")
        s.ticks(trans + 1)
        s.send(Pkt(a, b, TCP, 4003 + first, 443, flags=ACK), 0, "no session")
    # RST from each side; a SYN opens the session anew, an answer to it brings the long timeout back
    for side in (0, 1):
        q = handshake(s, a, 4005 + side, b, 25)
        if side:
            s.send(s.reply(q, RST), 1, "in")
        else:
            s.send(Pkt(a, b, TCP, 4005 + side, 25, flags=RST), 0, "out")
        s.send(Pkt(a, b, TCP, 4005 + side, 25, flags=SYN | ACK), 0, "out")     # does not
        s.send(s.reply(q, SYN), 1, "in")                                       # does not
        s.ticks(trans)
        s.send(Pkt(a, b, TCP, 4005 + side, 25, flags=SYN), 0, "out")
        s.send(s.reply(q, SYN | ACK), 1, "in")
        s.ticks(trans + 1)
        s.send(s.reply(q), 1, "in")
        # a SYN on an open session changes nothing
        s.send(Pkt(a, b, TCP, 4005 + side, 25, flags=SYN), 0, "out")
        s.ticks(est)
        s.send(s.reply(q), 1, "in")
        s.ticks(est + 1)
    for proto, t in ((UDP, udp), (ICMP, icmp)):
        q = s.send(Pkt(a, b, proto, 777, 53, b"question"), 0, "out")
        s.ticks(t)
        s.send(s.reply(q, data=b"answer"), 1, "in")
        s.ticks(t)
        s.send(s.reply(q, data=b"more"), 1, "in")
        s.ticks(t + 1)
        s.send(s.reply(q), 1, "no session")
    # only SYN alone opens
    for f in range(32):
        if f & (SYN | ACK | FIN | RST) != SYN:
            s.send(Pkt(a, b, TCP, 4100 + f, 80, flags=f), 0, "no session")
    s.check()


def remote(s, rng, base):
    """Only the right remote end gets in."""
    a, b = NET | base, ip("203.0.113.9")
    for proto in (TCP, UDP, ICMP):
        q = s.send(Pkt(a, b, proto, 5001, 53, flags=SYN), 0, "out")
        r = s.reply(q)
        s.send(r, 1, "in")
        for bit in (0, 7, 15, 16, 31):
            s.send(Pkt(r.src ^ 1 << bit, r.dst, proto, r.sport, r.dport, itype=0), 1, "no session")
        if proto != ICMP:
            for bit in (0, 8, 15):
                s.send(Pkt(r.src, r.dst, proto, r.sport ^ 1 << bit, r.dport), 1, "no session")
        for other in {TCP, UDP, ICMP} - {proto}:
            s.send(Pkt(r.src, r.dst, other, r.sport if other != ICMP else 0, r.dport, itype=0), 1, "no session")
        for bit in range(16):
            s.send(Pkt(r.src, r.dst, proto, r.sport, r.dport ^ 1 << bit, itype=0), 1)
        # another connection of the same host
        for sp, dst, dp in ((5001, b + 1, 53), (5001, b, 54), (5000, b, 53)):
            s.send(Pkt(a, dst, proto, sp, dp, flags=SYN), 0)
        s.send(Pkt(a + 1, b, proto, 5001, 53, flags=SYN), 0)
    s.check()


def formats(s, rng, base):
    """Everything that is malformed or unsupported, and its nearest neighbours that are not."""
    a, b = NET | base, ip("192.0.2.33")
    q = {p: s.send(Pkt(a, b, p, 6000, 99, flags=SYN), 0, "out") for p in (TCP, UDP, ICMP)}

    def one(p, res, **e):
        for dir in (0, 1):
            x = Pkt(a, b, p, 6000, 99, b"0123456789abcdef", ACK, pad=e.pop("pad", 0) if dir == 0 else 0) if dir == 0 else \
                s.reply(q[p], data=b"0123456789abcdef")
            f = x.frame(**e)
            if res:
                s.raw(f, dir, res)
            else:
                r, y = s.judge(x, dir)
                assert y
                s.raw(f, dir, r, y.frame(**e))
    for p in (TCP, UDP, ICMP):
        full = {TCP: 40, UDP: 28, ICMP: 28}[p]
        one(p, None)
        for v in (0x35, 0x55, 0x65, 0x05, 0xC5):
            one(p, "malformed", vihl=v)
        for v in (0x44, 0x40):
            one(p, "malformed", vihl=v)
        for i in range(16):
            one(p, "malformed", csum=1 << i)
        one(p, "malformed", total=full + 17)             # one byte more than there is
        one(p, "malformed", total=full + 16 + 2048)
        one(p, "malformed", total=full + 16 + 32768)
        one(p, "malformed", total=full - 1)
        one(p, "malformed", total=19)
        one(p, "malformed", total=0)
        for cut in (1, 7, 8, 9, 13, 14, 15, 16, 24, 32, 33, 34, 40, 41, 14 + full + 15):
            one(p, "malformed", cut=cut)
        one(p, "unsupported", opt=b"\1\1\1\0")
        one(p, "unsupported", opt=b"\1" * 40)
        one(p, "unsupported", frag=0x2000)               # more fragments
        for i in range(13):
            one(p, "unsupported", frag=1 << i)
        one(p, None, frag=0)
        one(p, "unsupported", type=0x86DD)
        one(p, "unsupported", type=0x8100)
        one(p, "unsupported", type=0x0801)
        one(p, "unsupported", type=0x0900)
    for d in range(5):
        one(TCP, "malformed", doff=d)
    # packets without data: the shortest frames, with and without padding
    for p in (TCP, UDP, ICMP):
        for pad in (0, 1, 5, 18):
            s.send(Pkt(a, b, p, 6000, 99, flags=ACK, pad=pad), 0, "out")
    # a fragment or another protocol need not hold a whole header
    for proto, n, fr in ((TCP, 8, 0x2001), (UDP, 0, 0x0100), (47, 0, 0), (2, 8, 0), (41, 3, 0), (0, 5, 0), (7, 30, 0), (16, 30, 0), (22, 40, 0)):
        for dir in (0, 1):
            x = Pkt(a, b, 255, 0, 0, bytes(n))
            x.proto = proto
            y = Pkt(a, b, proto, 0, 0)
            f = y.mac + b"\x08\0" + struct.pack("!BBHHHBBHII", 0x45, 0, 20 + n, 0, fr, 64, proto, 0, a, b)
            c = 0xFFFF - ones(f[14:])
            f = f[:24] + struct.pack("!H", c) + f[26:] + bytes(n)
            s.raw(f, dir, "unsupported")
    # ICMP types
    for t in (0, 3, 5, 8, 11, 13, 24, 40, 72, 136):
        for dir in (0, 1):
            x = Pkt(a, b, ICMP, 6000, 0, b"ping", itype=t) if dir == 0 else s.reply(q[ICMP])
            x.itype = t
            if t == (0 if dir else 8):
                s.send(x, dir)
            else:
                s.raw(x.frame(), dir, "unsupported")
    # ARP, let through and not
    arp = b"\xff" * 6 + b"\2" * 6 + b"\x08\x06" + bytes(range(28))
    for on in (0, 1):
        s.arp = on
        s.write(0, on << 1 | s.permit)
        for dir in (0, 1):
            for n in (14, 42, 60):
                f = (arp + bytes(60))[:n]
                s.raw(f, dir, "arp" if on else "unsupported", f if on else None)
            s.raw(arp[:13], dir, "malformed")
    # lengths up to the limit and beyond
    for n in (1535, 1536, 1537, 1544, 1545, 2100):
        for dir in (0, 1):
            data = bytes(rng.getrandbits(8) for _ in range(n - 42))
            x = Pkt(a, b, UDP, 6000, 99, data) if dir == 0 else s.reply(q[UDP], data=data)
            if n <= 1536:
                s.send(x, dir, "in" if dir else "out")
            else:
                s.raw(x.frame(), dir, "malformed")
        s.raw((arp + bytes(3000))[:n], 0, "arp" if n <= 1536 else "malformed", (arp + bytes(3000))[:n] if n <= 1536 else None)
    s.check()


def addresses(s, rng, base):
    a, b = NET | base, ip("192.0.2.40")
    q = s.send(Pkt(a, b, UDP, 6100, 99), 0, "out")
    s.send(Pkt(a ^ 1 << 16, b, UDP, 6100, 99), 0, "address")
    s.send(Pkt(a ^ 1 << 31, b, UDP, 6100, 99), 0, "address")
    s.send(Pkt(a, s.pub, UDP, 6100, 99), 0, "address")
    s.send(Pkt(a, s.pub + s.pool - 1, UDP, 6100, 99), 0, "address")
    s.send(Pkt(a, s.pub + s.pool, UDP, 6100, 99), 0, "out")
    s.send(Pkt(a, s.pub - 1, UDP, 6100, 99), 0, "out")
    r = s.reply(q)
    s.send(Pkt(NET | 77, r.dst, UDP, 99, r.dport), 1, "address")
    s.send(Pkt(b, s.pub + s.pool, UDP, 99, r.dport), 1, "address")
    s.send(Pkt(b, s.pub - 1, UDP, 99, r.dport), 1, "address")
    s.send(Pkt(b, a, UDP, 99, 6100), 1, "address")
    s.send(r, 1, "in")
    s.check()


def checksums(s, rng, base):
    """Values around zero, wrong checksums, no checksum."""
    a, b = NET | base, ip("198.51.100.99")
    for p in (UDP, TCP, ICMP):
        q = s.send(Pkt(a, b, p, 6200, 7, flags=SYN), 0, "out")
        for dir in (0, 1):
            for want in (0, 1, 0xFFFE):                  # checksum after and before the translation
                for after in (0, 1):
                    x = Pkt(a, b, p, 6200, 7, b"\0\0", ACK) if dir == 0 else s.reply(q, data=b"\0\0")
                    y = s.judge(x, dir)[1] if after else x
                    y.data = b"\0\0"
                    f = y.frame()
                    at = {UDP: 40, TCP: 50, ICMP: 36}[p]
                    c = int.from_bytes(f[at:at + 2], "big") % 0xFFFF
                    x.data = struct.pack("!H", (c - want) % 0xFFFF)
                    y.data = x.data
                    assert int.from_bytes(y.frame()[at:at + 2], "big") % 0xFFFF == want % 0xFFFF
                    s.send(x, dir)
            for bad in (1, 0x8000, 0xFFFE):
                x = Pkt(a, b, p, 6200, 7, b"zz", ACK, bad=bad) if dir == 0 else s.reply(q, data=b"zz", bad=bad)
                s.send(x, dir)
            if p == UDP:
                s.send(Pkt(a, b, p, 6200, 7, b"none", nocsum=True) if dir == 0 else s.reply(q, data=b"none", nocsum=True), dir)
    s.check()


def rules(s, rng, base):
    b = ip("198.18.0.0")
    port = [9000]

    def probe(src, dst, proto, dp, want):
        port[0] += 1
        s.send(Pkt(src, dst, proto, port[0], dp, flags=SYN), 0, "out" if want else "rule")
        s.ticks(max(s.tmo) + 1)
    # each rule alone, with every field met and missed
    for i in range(16):
        a = NET | base + i
        for permit in (0, 1):
            s.permit = 1 - permit
            s.write(0, s.arp << 1 | s.permit)
            s.rule(i, permit, a, 0xFFFFFFFF, b | i << 8, 0xFFFFFF00, 100 + i, 200 + i, (TCP, UDP, ICMP)[i % 3])
            pr = (TCP, UDP, ICMP)[i % 3]
            probe(a, b | i << 8 | 5, pr, 100 + i, permit)
            probe(a, b | i << 8 | 200, pr, 200 + i, permit)
            probe(a, b | i << 8 | 5, pr, 99 + i, permit if pr == ICMP else 1 - permit)
            probe(a, b | i << 8 | 5, pr, 201 + i, permit if pr == ICMP else 1 - permit)
            probe(a ^ 1 << rng.randrange(16), b | i << 8 | 5, pr, 150, 1 - permit)
            probe(a, b | (i ^ 1) << 8 | 5, pr, 150, 1 - permit)
            probe(a, b | i << 8 | 5, (UDP, ICMP, TCP)[i % 3], 150, 1 - permit)
            s.rule(i, permit, a, 0xFFFFFFFF, b | i << 8, 0xFFFFFF00, 100 + i, 200 + i, (TCP, UDP, ICMP)[i % 3], v=0)
            probe(a, b | i << 8 | 5, pr, 150, 1 - permit)
    # the first match decides
    s.permit = 0
    s.write(0, s.arp << 1)
    for i in range(16):
        s.rule(i, i % 2, NET | base, 0xFFFFFFFF, 0, 0, 1000 + i, 2000 - i, None)
    for i in range(17):
        probe(NET | base, b, UDP, 999 + i, 0 if i == 0 else 0)
        probe(NET | base, b, TCP, 2001 - i, 0)
    for i in range(16):
        s.rule(i, 1 - i % 2, NET | base, 0xFFFFFFFF, 0, 0, 1000 - i, 2000 + i, None)
        s.rule(i, i % 2, NET | base, 0xFFFFFFFF, 0, 0, 1000 - i, 2000 + i, None)
    for i in range(17):
        probe(NET | base, b, UDP, 1000 - i, i < 16 and i % 2)
        probe(NET | base, b, TCP, 2000 + i, i < 16 and i % 2)
    # rules decide on new sessions only
    q = s.send(Pkt(NET | base, b, UDP, 8999, 999), 0, "out")
    for i in range(16):
        s.rule(i, 0, v=1)
    s.send(Pkt(NET | base, b, UDP, 8999, 999), 0, "out")
    s.send(s.reply(q), 1, "in")
    s.send(Pkt(NET | base, b, UDP, 8998, 999), 0, "rule")
    for i in range(16):
        s.rule(i, v=0)
    s.permit = 1
    s.write(0, s.arp << 1 | 1)
    s.check()


def full_set(s, rng, base):
    """Five sessions for one set; the fifth fits once one of the four has ended."""
    a, b = NET | base, ip("198.51.100.200")
    want = None
    ports = []
    for sp in range(1024, 1 << 24):
        src, x = a + (sp >> 16), sp & 0xFFFF
        h = s.hash(src, b, x, 123, UDP)
        want = h if want is None else want
        if h == want:
            ports.append((src, x))
            if len(ports) == 6:
                break
    q = []
    for src, sp in ports[:4]:
        q.append(s.send(Pkt(src, b, UDP, sp, 123), 0, "out"))
    s.ticks(1)
    s.send(Pkt(*ports[4][:1], b, UDP, ports[4][1], 123), 0, "full")
    for i in (0, 1, 3):
        s.send(s.reply(q[i]), 1, "in")
    s.ticks(s.tmo[2])
    s.send(Pkt(ports[4][0], b, UDP, ports[4][1], 123), 0, "out")
    s.send(Pkt(ports[5][0], b, UDP, ports[5][1], 123), 0, "full")
    s.send(s.reply(q[2]), 1)                             # its place belongs to another remote port of the same host now
    for i in (0, 1, 3):
        s.send(s.reply(q[i]), 1, "in")
    s.check()
    s.ticks(s.tmo[2] + 1)
    s.check()


def traffic(s, rng, count, hosts, ports, every=40, tick=30, long=False):
    """Random traffic of a few hosts; answers follow what has left."""
    left = []
    for i in range(count):
        proto = rng.choice((TCP, TCP, UDP, ICMP))
        data = bytes(rng.getrandbits(8) for _ in range(rng.choice((0, 1, 2, 3, 6, 9, 14, 20, 30) + ((200, 700) if long else ()))))
        kw = dict(data=data, seq=rng.getrandbits(32), tos=rng.getrandbits(8), ident=rng.getrandbits(16), pad=rng.choice((0, 0, 0, 3, 12)),
                  mac=bytes(rng.getrandbits(8) for _ in range(12)))
        r = rng.random()
        if r < 0.5 or not left:
            fl = rng.choice((SYN, SYN, SYN, ACK, ACK, ACK | FIN, RST, SYN | ACK))
            p = Pkt(NET | rng.randrange(1, hosts + 1), ip("93.184.0.0") + rng.randrange(hosts), proto, 1024 + rng.randrange(ports),
                    0 if proto == ICMP else rng.choice((53, 80, 443)), flags=fl, **kw)
            q = s.send(p, 0)
            if q:
                left.append(q)
                left = left[-60:]
        elif r < 0.93:
            q = rng.choice(left)
            s.send(s.reply(q, rng.choice((ACK, ACK, ACK, SYN | ACK, FIN | ACK, RST)), **kw), 1)
        else:
            q = rng.choice(left)
            p = s.reply(q, ACK, **kw)
            e = rng.choice((dict(csum=0x10), dict(frag=0x2000), dict(vihl=0x46), dict(cut=rng.randrange(1, 40)), dict(type=0x86DD)))
            f = p.frame(**e)
            s.raw(f, 1, "malformed" if "csum" in e or "cut" in e else "unsupported")
        if tick and rng.randrange(tick) == 0:
            s.ticks(rng.choice((1, 3, s.tmo[3], s.tmo[2], s.tmo[1], s.tmo[1] + 1)))
        if rng.randrange(every) == 0 and i % 5 == 0:
            s.check()
    s.check()


def speed(s, rng, frames):
    """Frames of 8 beats at one beat per clock."""
    a, b = NET | 9, ip("192.0.2.77")
    q = s.send(Pkt(a, b, UDP, 6300, 5), 0, "out")
    s.drain()
    s.cmd(7, 1)
    for i in range(frames):
        d = bytes(rng.getrandbits(8) for _ in range(rng.randrange(15, 23)))
        s.send(Pkt(a, b, UDP, 6300, 5, d) if i % 2 else s.reply(q, data=d), 1 - i % 2)
    s.drain()
    s.cmd(7, 0)
    s.check()


def reopen(s, rng, base):
    """What a session takes over from the one before it: nothing."""
    a, b = NET | base, ip("198.51.100.8")
    est, trans, udp, icmp = s.tmo
    sp = 7000

    def pkt(f):
        return Pkt(a, b, TCP, sp, 80, flags=f)
    # closed, then a segment that opens it anew or not; idle for longer than the short timeout
    for last, dir in ((SYN, 0), (SYN | ACK, 0), (ACK, 0), (SYN, 1), (SYN | ACK, 1)):
        for answer in (0, 1):
            sp += 1
            q = handshake(s, a, sp, b, 80)
            s.send(pkt(RST), 0, "out")
            s.send(s.reply(q, last) if dir else pkt(last), dir, "in" if dir else "out")
            if answer:
                s.send(s.reply(q), 1, "in")
            s.ticks(trans + 1)
            s.send(s.reply(q), 1, "in" if answer and last == SYN and not dir else "no session")
            s.ticks(est + 1)
    # closed by FIN from both sides and opened anew: one FIN does not close it
    for side in (0, 1):
        sp += 1
        q = handshake(s, a, sp, b, 80)
        s.send(pkt(FIN | ACK), 0, "out")
        s.send(s.reply(q, FIN | ACK), 1, "in")
        s.send(pkt(SYN), 0, "out")
        s.send(s.reply(q, SYN | ACK), 1, "in")
        s.send(s.reply(q, FIN | ACK) if side else pkt(FIN | ACK), side)
        s.ticks(trans + 1)
        s.send(s.reply(q), 1, "in")
        s.ticks(est + 1)
    # ended by timeout; the next one takes the same place, mostly before the sweep has been there
    for i in range(6):
        sp += 1
        for closed in (0, 1):
            q = handshake(s, a, sp, b, 80)
            if closed:
                s.send(pkt(RST), 0, "out")
            s.ticks((trans if closed else est) + 1)
            q = s.send(pkt(SYN), 0, "out")
            if closed:
                s.send(s.reply(q), 1, "in")
            s.ticks(trans + 1)
            s.send(s.reply(q), 1, "in" if closed else "no session")
            s.ticks(est + 1)
    # a segment that is denied by the rules and would not open a session either
    s.permit = 0
    s.write(0, s.arp << 1)
    s.send(pkt(ACK), 0, "rule")
    s.permit = 1
    s.write(0, s.arp << 1 | 1)


def neighbours(s, rng):
    """Two connections in one set that differ in a single bit, for every bit; the key is chosen so that they meet."""
    s.setup(s.pub, 0, 0xC0000000)
    flow = (ip("10.1.2.3"), ip("198.51.100.9"), 7777, 443)
    pairs = [(UDP, 1 << i, 0, 0, 0, UDP) for i in range(30)] + [(UDP, 0, 1 << i, 0, 0, UDP) for i in range(30)] + \
            [(UDP, 0, 0, 1 << i, 0, UDP) for i in range(16)] + [(UDP, 0, 0, 0, 1 << i, UDP) for i in range(16)] + \
            [(TCP, 0, 0, 0, 0, UDP), (UDP, 0, 0, 0, 0, TCP)]
    for p0, d0, d1, d2, d3, p1 in pairs:
        one = Pkt(flow[0], flow[1], p0, flow[2], flow[3], b"one", SYN)
        two = Pkt(flow[0] ^ d0, flow[1] ^ d1, p1, flow[2] ^ d2, flow[3] ^ d3, b"two", SYN)
        while True:
            s.key = rng.getrandbits(128)
            if s.hash(one.src, one.dst, one.sport, one.dport, p0) == s.hash(two.src, two.dst, two.sport, two.dport, p1):
                break
        s.hashkey(s.key)
        q = [s.send(one, 0, "out"), s.send(two, 0, "out")]
        assert q[0].sport != q[1].sport
        for r in q:
            s.send(s.reply(r), 1, "in")
        s.send(one, 0, "out")
        s.ticks(max(s.tmo) + 1)
    s.setup(s.pub, NET, MASK)


def headers(s, rng, base):
    """IP header sums with large carries and checksums around zero; what is malformed although nothing further in would be looked at."""
    a, b = NET | 0xFFFF, ip("223.255.255.255")
    q = s.send(Pkt(a, b, UDP, 6600, 7, tos=255, ident=0xFFFF), 0, "out")
    s.send(s.reply(q, tos=255, ident=0xFFFF), 1, "in")
    for dir in (0, 1):
        for want in (*range(8), *range(0xFFF0, 0xFFFF)):
            x = Pkt(a, b, UDP, 6600, 7) if dir == 0 else s.reply(q)
            y = s.judge(x, dir)[1]
            now = int.from_bytes(y.frame()[24:26], "big")
            x.ident = (now - want) % 0xFFFF
            y = s.send(x, dir)
            assert int.from_bytes(y.frame()[24:26], "big") == want
    for dir in (0, 1):
        x = Pkt(a, b, UDP, 6600, 7, b"0123456789") if dir == 0 else s.reply(q, data=b"0123456789")
        for cut in (33, 34):
            s.raw(x.frame(opt=b"\1" * 8, cut=cut), dir, "unsupported" if cut == 34 else "malformed")
        for proto in (TCP, UDP, ICMP):                   # the longest IP length
            y = Pkt(a, b, proto, 6600, 7, b"0123456789")
            s.raw(y.frame(total=65535), dir, "malformed")
        for total in (19, 20):
            s.raw(x.frame(total=total, frag=0x2000), dir, "unsupported" if total == 20 else "malformed")
            f = bytearray(x.frame(total=total))
            f[23] = 47
            f[24:26] = b"\0\0"
            f[24:26] = struct.pack("!H", 0xFFFF - ones(bytes(f[14:34])))
            s.raw(bytes(f), dir, "unsupported" if total == 20 else "malformed")


def blocked(s, rng, turns, long):
    """The output stands still until nothing more is taken: many short frames fill the descriptors, long ones the buffer.
    long is the number of long frames: more than the buffer holds, and less than there are descriptors."""
    a, b = NET | 11, ip("192.0.2.78")
    q = s.send(Pkt(a, b, UDP, 6400, 5), 0, "out")
    for turn in range(turns):
        for kind in range(3):
            s.drain()
            s.cmd(10, 0)
            s.send(Pkt(a, b, UDP, 6400, 5, bytes(rng.getrandbits(8) for _ in range(40 + turn))), 0, "out")
            for i in range((70, 70, long)[kind]):
                if kind == 0:
                    # mostly one beat, with others between them, so that a lost descriptor shows
                    s.raw(Pkt(a, b, UDP, 6400, 5).frame()[:rng.choice((1, 3, 6, 8, 8, 14, 23))], i % 2, "malformed")
                else:
                    d = bytes(rng.getrandbits(8) for _ in range(rng.randrange(8) if kind == 1 else 1494 - rng.randrange(8)))
                    s.send(Pkt(a, b, UDP, 6400, 5, d) if i % 2 else s.reply(q, data=d), 1 - i % 2)
    s.check()


def whole_table(s, rng):
    """Every place taken, then all sessions end together."""
    n, left = 0, []
    s.check()
    assert not any(x for v in s.sets.values() for x in v)
    while n < 1 << s.li:
        p = Pkt(NET | rng.randrange(1, 60000), ip("198.51.100.3"), rng.choice((UDP, TCP)), rng.randrange(1024, 65536), 53, flags=SYN)
        if None in s.sets.get(s.hash(p.src, p.dst, p.sport, p.dport, p.proto), [None]):
            left.append(s.send(p, 0, "out"))
            n += 1
    s.check()
    assert len({(q.src, q.sport) for q in left}) == n
    for i in range(20):
        s.send(Pkt(NET | 60001 + i, ip("198.51.100.3"), UDP, 1024 + i, 53), 0, "full")
    for q in left:
        s.send(s.reply(q), 1, "in")
    s.check()
    s.ticks(9001)
    s.check()


def long_timeouts(s):
    """Close to the limit set by the 16 bits of the time, and the complement, so that each register has every bit 0 and 1."""
    a, b = NET | 12, ip("192.0.2.79")
    for t in (65300, 65535 - 65300):
        s.timeouts(t, t, t, t)
        syn = Pkt(a, b, TCP, 6501, 5, flags=SYN)
        q = [handshake(s, a, 6500, b, 5)] + [s.send(Pkt(a, b, p, 6502, 5), 0, "out") for p in (UDP, ICMP)]
        s.send(syn, 0, "out")
        s.ticks(t)
        for x in q:
            s.send(s.reply(x), 1, "in")
        s.send(syn, 0, "out")
        s.ticks(t + 1)
        for x in q:
            s.send(s.reply(x), 1, "no session")
        s.send(Pkt(a, b, TCP, 6501, 5, flags=ACK), 0, "no session")
        s.check()


def registers(s, rng):
    """Every bit of the addresses, masks and ports in the registers, as 0 and as 1. The neighbours that are dropped have
    another identification: translated, they could otherwise look like the packet they differ from in one bit."""
    full = 0xFFFFFFFF
    pub, net, mask, b = (rng.getrandbits(32) for _ in range(4))
    for inv in (0, full):
        s.setup(pub ^ inv, net ^ inv, mask ^ inv, permit=1, arp=0)
        src = net ^ inv ^ ~(mask ^ inv) & full           # differs from the register wherever the mask lets it
        q = s.send(Pkt(src, b, UDP, 6700, 5), 0, "out")
        r = s.reply(q)
        s.send(r, 1, "in")
        for i in range(32):
            if (mask ^ inv) >> i & 1:
                s.send(Pkt(src ^ 1 << i, b, UDP, 6700, 5, ident=1), 0, "address")
            s.send(Pkt(r.src, r.dst ^ 1 << i, UDP, r.sport, r.dport, ident=1), 1, "address")
    # rules that differ in all fields: the packet that matches, and with full masks its neighbours in every bit
    s.setup(pub, 0, 0, permit=0, arp=0)
    base = [(rng.getrandbits(32), rng.getrandbits(32), rng.randrange(1, 65535)) for _ in range(16)]
    for inv, m in ((0, full), (full, full), (full, 0)):
        for i, (src, dst, port) in enumerate(base):
            port ^= inv & 0xFFFF
            s.rule(i, 1, src ^ inv, m, dst ^ inv, m, port, port, UDP)
        for i, (src, dst, port) in enumerate(base):
            if m:
                src, dst = src ^ inv, dst ^ inv          # with the masks at 0 all bits differ from the rule
            port ^= inv & 0xFFFF
            sp = next(x for x in range(1024, 65536) if s.hash(src, dst, x, port, UDP) == i % (1 << s.lset))
            s.send(Pkt(src, dst, UDP, sp, port), 0, "out")
            for d in (-1, 1):
                s.send(Pkt(src, dst, UDP, sp, port + d, ident=1), 0, "rule")
            if m and not inv:
                for k in range(32):
                    s.send(Pkt(src ^ 1 << k, dst, UDP, sp, port, ident=1), 0, "rule")
                    s.send(Pkt(src, dst ^ 1 << k, UDP, sp, port, ident=1), 0, "rule")
        s.ticks(max(s.tmo) + 1)
    for i in range(16):
        s.rule(i, v=0)
    s.check()


def wide(s, pub):
    """For the larger tables, right after the reset: addresses and hash key with all bits in use, a rule, ARP, and
    the sessions in the table and ended, known without a sweep since a packet has come for each that has ended."""
    keep, s.rng = s.rng, random.Random(s.lset)
    rng = s.rng
    s.clearing(1)
    s.setup(pub, 0, 0, permit=0)
    s.raw(b"\xff" * 6 + b"\2" * 6 + b"\x08\x06" + bytes(28), 0, "arp", b"\xff" * 6 + b"\2" * 6 + b"\x08\x06" + bytes(28))
    s.send(Pkt(NET | 1, ip("192.0.2.1"), TCP, 1110, 80, flags=SYN), 0, "rule")
    s.rule(15, 1)
    key = rng.getrandbits(128)
    for k in (key, key ^ (1 << 128) - 1):
        s.hashkey(k)
        p = [Pkt(rng.getrandbits(32), rng.getrandbits(32), TCP, rng.getrandbits(16), rng.getrandbits(16), flags=SYN) for _ in range(40)]
        for x in p:
            s.send(x, 0, "out")
        s.check_now(table=True)
        s.ticks(241)
        for x in p:
            x.flags = ACK
            s.send(x, 0, "no session")
        s.check_now(table=True)
    s.rule(15, v=0)
    s.hashkey(KEY >> 192)
    s.rng = keep


def build(name, lset, seed, big, cut=False):
    s = Script(name, lset, seed)
    rng = s.rng
    pub = ip("203.0.112.0") + 8 * rng.randrange(8)
    if not big:
        # the part that is repeated after each reset: it needs every register, and reads every counter
        s.cmd(9, 0)
        s.check()
        s.setup(pub, NET, MASK, permit=0, arp=1)
        s.timeouts(30, 12, 15, 7)
        s.rule(3, 1, proto=UDP)
        s.rule(9, 1, NET | 5, 0xFFFFFFFF, lo=80, hi=80, proto=TCP)
        q = handshake(s, NET | 5, 1111, ip("192.0.2.1"), 80)
        u = s.send(Pkt(NET | 6, ip("192.0.2.2"), UDP, 1112, 53, b"some more data here"), 0, "out")
        s.send(s.reply(u, data=b"an answer"), 1, "in")
        s.send(Pkt(NET | 6, ip("192.0.2.2"), TCP, 1112, 80, flags=SYN), 0, "rule")
        s.send(s.reply(q, RST), 1, "in")
        s.ticks(12)
        s.send(s.reply(q), 1, "in")
        s.ticks(4)
        s.send(s.reply(u), 1, "no session")
        s.ticks(9)
        s.send(s.reply(q), 1, "no session")
        s.send(Pkt(NET | 6, ip("192.0.2.2"), UDP, 1113, 53), 0, "out")
        s.check()
        s.cmd(9, 1)
        s.ticks(301)
    else:
        s.checks = 0 if cut else 1                       # sweeps of the whole table before the one at the end
        wide(s, pub)
        s.setup(pub, NET, MASK)
        # the timeouts after reset
        q = handshake(s, NET | 3, 1111, ip("192.0.2.1"), 80)
        s.ticks(7440)
        s.send(s.reply(q), 1, "in")
        s.ticks(7441)
        s.send(s.reply(q), 1, "no session")
        for proto, t in ((TCP, 240), (UDP, 300), (ICMP, 60)):
            for more in (0, 1):
                q = s.send(Pkt(NET | 3, ip("192.0.2.1"), proto, 1112 + more, 80, flags=SYN), 0, "out")
                s.ticks(t + more)
                s.send(s.reply(q), 1, "no session" if more else "in")
    if not big:
        s.setup(pub, NET, MASK)
        for i in range(16):
            s.rule(i, v=0)
    s.timeouts(40, 11, 17, 5)
    s.hashkey(s.key)
    sessions(s, rng, 0x0101)
    remote(s, rng, 0x0201)
    addresses(s, rng, 0x0301)
    s.ticks(100)
    checksums(s, rng, 0x0401)
    full_set(s, rng, 0x0501)
    s.hashkey(rng.getrandbits(128))
    s.ticks(100)
    if not big:
        formats(s, rng, 0x0601)
        s.ticks(100)
        rules(s, rng, 0x0701)
    speed(s, rng, 60)
    s.ticks(100)
    s.timeouts(400, 110, 170, 50)
    traffic(s, rng, 200 if cut else 400 if big else 900, 60 if big else 6, 50 if big else 4, long=not big)
    # the time wraps
    if not big:
        for _ in range(4):
            s.ticks(16000)
            traffic(s, rng, 60, 4, 4, tick=10)
    # ticks while frames are under way, far from any timeout
    s.timeouts(9000, 9000, 9000, 9000)
    s.ticks(9001)
    for _ in range(150 if not big else 40):
        s.cmd(8, 0)
        s.now += 1
        traffic_one(s, rng)
    s.timeouts(40, 11, 17, 5)
    reopen(s, rng, 0x0801)
    if not big:
        neighbours(s, rng)
        headers(s, rng, 0x0901)
    if cut:
        s.check_now()                                    # a sweep takes 2^19 clocks
    else:
        s.checks = max(s.checks, 1)
        s.check()
    s.timeouts(9000, 9000, 9000, 9000)
    if big:
        blocked(s, rng, 1, 16)
    else:
        blocked(s, rng, 3, 6)
        s.ticks(9001)
        whole_table(s, rng)
        long_timeouts(s)
        registers(s, rng)
    # long against the 24 frames that may wait for their lookup before in_ready falls
    s.setup(pub, NET, MASK)
    speed(s, rng, 400)
    s.write_files()
    for r in REASONS:
        assert any(k[0] == r for k in s.seen), r


def resets(name, lset, seed):
    """Resets that find something to go wrong with."""
    s = Script(name, lset, seed)
    rng = s.rng
    pub, a, b = ip("203.0.112.8"), NET | 21, ip("192.0.2.90")
    s.check()
    # a lookup is under way; the registers are written again before the table has been cleared, so that a lookup left
    # over from before the reset would open a session. A SYN, and a datagram for a session that exists
    for d in range(48):
        for again in (0, 1):
            s.setup(pub, NET, MASK)
            p = Pkt(a, b, UDP if again else TCP, 7100, 53, b"left over", SYN)
            if again:
                s.send(p, 0, "out")
                s.drain()
            s.send(p, 0, "out")
            s.reset(max(d - 8, 0) & ~7, d & 7, offer=d % 2, packet=d < 8)
            s.setup(pub, NET, MASK)
            s.clearing(1)
            s.check()
    # every place taken, and none of it left after the reset
    s.setup(pub, NET, MASK)
    left = []
    while len(left) < 1 << s.li:
        p = Pkt(NET | rng.randrange(1, 60000), b, UDP, rng.randrange(1024, 65536), 53)
        if None in s.sets.get(s.hash(p.src, p.dst, p.sport, p.dport, p.proto), [None]):
            left.append(s.send(p, 0, "out"))
    s.check()
    s.reset()
    s.setup(pub, NET, MASK)
    for q in left:
        s.send(s.reply(q), 1, "no session")
    s.check()
    # sessions of every set end, found by the sweep in the clocks around the reset
    for turn in range(4):
        for slot in range(8):
            s.setup(pub, NET, MASK)
            s.timeouts(9, 9, 9, 9)
            while len(s.sets) < 1 << lset:
                p = Pkt(NET | rng.randrange(1, 60000), b, UDP, rng.randrange(1024, 65536), 53)
                if s.hash(p.src, p.dst, p.sport, p.dport, p.proto) not in s.sets:
                    s.send(p, 0, "out")
            s.ticks(10)
            s.reset(turn * 8, slot, offer=turn % 2)
            for i in range(1 << lset - 1):               # for as long as it takes to clear the table, and no longer
                s.clearing(1)
            s.clearing(0)
            s.check()
    # every register changed, then the values after a reset
    for turn in range(2):
        s.setup(pub, NET, MASK)
        s.timeouts(9, 8, 7, 6)
        s.hashkey(rng.getrandbits(128))
        for i in range(16):
            s.rule(i, 1, lo=1000 + i, hi=1000 + i, proto=(TCP, UDP)[turn])
        s.send(Pkt(a, b, UDP, 7200, 53), 0, "out")
        s.reset(offer=turn)
        s.raw(b"\xff" * 6 + b"\2" * 6 + b"\x08\x06" + bytes(28), turn, "unsupported")
        for i in range(16):
            s.send(Pkt(a, b, (TCP, UDP)[turn], 7300, 1000 + i, flags=SYN), 0, "rule")
        s.send(Pkt(a, pub, UDP, 7300, 53), 0, "rule")
        s.send(Pkt(a, 0, UDP, 7300, 53), 0, "address")
        s.mask = MASK
        s.write(3, MASK)
        for i in range(3):
            s.send(Pkt(21 + i, b, UDP, 7300, 53), 0, "rule")
        s.send(Pkt(a, b, UDP, 7300, 53), 0, "address")
        s.net = NET
        s.write(2, NET)
        s.permit = 1
        s.write(0, 1)
        q = handshake(s, a, 7301, b, 80)
        s.ticks(7440)
        s.send(s.reply(q), 1, "in")
        s.ticks(7441)
        s.send(s.reply(q), 1, "no session")
        for proto, t in ((TCP, 240), (UDP, 300), (ICMP, 60)):
            for more in (0, 1):
                q = s.send(Pkt(a, b, proto, 7302 + more, 80, flags=SYN), 0, "out")
                s.ticks(t + more)
                s.send(s.reply(q), 1, "no session" if more else "in")
        s.check()
        s.reset()
    s.check()
    s.write_files()


def traffic_one(s, rng):
    a, b = NET | rng.randrange(1, 5), ip("93.184.0.1")
    s.send(Pkt(a, b, rng.choice((UDP, TCP)), rng.randrange(2000, 2004), 80, bytes(rng.randrange(20)), SYN), 0)


if __name__ == "__main__":
    build("s4", 4, 4, False)
    build("s14", 14, 14, True)
    build("s16", 16, 16, True)
    build("c16", 16, 17, True, cut=True)                 # for the normal run
    resets("r4", 4, 5)
