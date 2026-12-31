#!/usr/bin/env python3
"""Rule sets, records and expected matches for tb_regex_nfa.sv (instance of the default size).

compile_rule() turns an expression into a position automaton (the configuration of the design). The expected
matches do not use it: Python's re decides for every end position of a record whether any start gives a match.
Only configuration words that differ from the rule set before are written.

Output, one item per line, hexadecimal:
  1 <address> <data>                       configuration word
  2 <last> <byte>                          input byte
  3 <offset> <last:1 seen:16 rules:16>     expected beat
  0 <items before this one> 0              end of the file
"""
import random
import re

E, P, R = 2, 64, 8
rng = random.Random(91)


# ---------------------------------------------------------------- expression -> position automaton
class Parser:
    """literals, escapes, classes, '.', groups (?:), |, * + ? {m} {m,} {m,n}; ^ at the start of an alternative"""

    def __init__(self, text):
        self.t, self.i = text, 0
        self.cls, self.bos_only, self.follow = [], set(), {}

    def peek(self):
        return self.t[self.i] if self.i < len(self.t) else ''

    def take(self, s):
        if self.t.startswith(s, self.i):
            self.i += len(s)
            return True
        return False

    def new(self, chars):
        self.cls.append(frozenset(chars))
        k = len(self.cls) - 1
        self.follow[k] = set()
        return False, {k}, {k}

    # each part is (nullable, first, last)
    def cat(self, a, b):
        for x in a[2]:
            self.follow[x] |= b[1]
        return a[0] and b[0], a[1] | (b[1] if a[0] else set()), b[2] | (a[2] if b[0] else set())

    def alt(self):
        parts = [self.seq()]
        while self.take('|'):
            parts.append(self.seq())
        return any(p[0] for p in parts), set().union(*(p[1] for p in parts)), set().union(*(p[2] for p in parts))

    def seq(self):
        anchored = self.take('^')
        a = (True, set(), set())
        while self.peek() not in ('', '|', ')'):
            a = self.cat(a, self.rep())
        if anchored:
            assert not a[0], 'an anchored alternative must not match the empty string'
            self.bos_only |= a[1]
        return a

    def rep(self):
        start = self.i
        a = self.atom()
        end = self.i
        while self.peek() and self.peek() in '*+?{':
            if self.take('*') or self.take('+'):
                for x in a[2]:
                    self.follow[x] |= a[1]
                a = (a[0] or self.t[self.i - 1] == '*', a[1], a[2])
            elif self.take('?'):
                a = (True, a[1], a[2])
            else:                               # write the copies out
                m = re.compile(r'\{(\d+)(,?)(\d*)\}').match(self.t, self.i)
                lo = int(m[1])
                hi = int(m[3]) if m[3] else (None if m[2] else lo)
                stop = m.end()
                part = self.t[start:end]
                text = part * lo + (part + '*' if hi is None else ''.join('(?:' + part for _ in range(hi - lo)) + ')?' * (hi - lo))
                # positions of the first copy are given up; they stay unreachable and are removed later
                sub, self.t, self.i = self.t, '(?:' + text + ')', 0
                a = self.atom()
                self.t, self.i = sub, stop
        return a

    def escape(self):
        c = self.t[self.i]
        self.i += 1
        if c == 'x':
            v = int(self.t[self.i:self.i + 2], 16)
            self.i += 2
            return {v}
        sets = {'d': r'\d', 'D': r'\D', 'w': r'\w', 'W': r'\W', 's': r'\s', 'S': r'\S'}
        if c in sets:
            digit, space = set(b'0123456789'), set(b' \t\n\r\f\v')
            word = digit | set(b'_') | set(range(65, 91)) | set(range(97, 123))
            s = {'d': digit, 'w': word, 's': space}[c.lower()]
            return set(range(256)) - s if c.isupper() else s
        return {{'n': 10, 'r': 13, 't': 9, '0': 0}.get(c, ord(c))}

    def member(self):
        if self.take('\\'):
            return self.escape()
        self.i += 1
        return {ord(self.t[self.i - 1])}

    def atom(self):
        if self.take('(?:'):
            a = self.alt()
            assert self.take(')')
            return a
        if self.take('.'):
            return self.new(range(256))
        if self.take('['):
            neg, s = self.take('^'), set()
            while not self.take(']'):
                lo = self.member()
                if self.peek() == '-' and self.t[self.i + 1] != ']':
                    self.i += 1
                    s |= set(range(min(lo), max(self.member()) + 1))
                else:
                    s |= lo
            return self.new(set(range(256)) - s if neg else s)
        if self.take('\\'):
            return self.new(self.escape())
        self.i += 1
        return self.new({ord(self.t[self.i - 1])})


def compile_rule(text):
    p = Parser(text)
    null, first, last = p.alt()
    assert p.i == len(text), text
    keep, todo = set(), set(first)
    while todo:
        x = todo.pop()
        keep.add(x)
        todo |= p.follow[x] - keep
    order = sorted(keep)
    num = {x: i for i, x in enumerate(order)}
    return dict(null=null, n=len(order), cls=[p.cls[x] for x in order], follow=[{num[y] for y in p.follow[x]} for x in order],
                any={num[x] for x in first - p.bos_only}, bos={num[x] for x in first & p.bos_only},
                last={num[x] for x in last & keep})


# ---------------------------------------------------------------- configuration words
out, regs = [], {}


def addr(kind, g, idx, word):
    return kind << 14 | g << 11 | idx << 3 | word


def load(groups):
    """groups: E lists of (expression, end_only, once)"""
    want = {}
    for g, rules in enumerate(groups):
        cls, fol, acc = [0] * 256, [0] * P, [0] * R
        fany = fbos = once = endo = base = 0
        for r, (text, e, o) in enumerate(rules):
            a = compile_rule(text)
            assert base + a['n'] <= P, 'rules do not fit: %d' % (base + a['n'])
            for i in range(a['n']):
                for c in a['cls'][i]:
                    cls[c] |= 1 << (base + i)
                fol[base + i] = sum(1 << (base + j) for j in a['follow'][i])
            fany |= sum(1 << (base + i) for i in a['any'])
            fbos |= sum(1 << (base + i) for i in a['bos'])
            acc[r] = sum(1 << (base + i) for i in a['last'])
            once |= o << r
            endo |= e << r
            base += a['n']
        for w in range(P // 32):
            for c in range(256):
                want[addr(0, g, c, w)] = cls[c] >> 32 * w & 0xffffffff
            for i in range(P):
                want[addr(1, g, i, w)] = fol[i] >> 32 * w & 0xffffffff
            for r in range(R):
                want[addr(2, g, r, w)] = acc[r] >> 32 * w & 0xffffffff
            want[addr(3, g, 0, w)] = fany >> 32 * w & 0xffffffff
            want[addr(3, g, 1, w)] = fbos >> 32 * w & 0xffffffff
        want[addr(3, g, 2, 0)] = once
        want[addr(3, g, 3, 0)] = endo
    items = [(a, d) for a, d in want.items() if regs.get(a) != d]
    rng.shuffle(items)
    out.extend('1 %x %x' % i for i in items)
    regs.update(want)


# ---------------------------------------------------------------- expected beats, by re
stats = dict(records=0, bytes=0, beats=0, reports=0, held=0)
fired = set()


def record(groups, data, tag):
    prog = [(g * R + r, re.compile(t.encode('latin1'), re.S), e, o)
            for g, rules in enumerate(groups) for r, (t, e, o) in enumerate(rules)]
    seen = 0
    stats['records'] += 1
    stats['bytes'] += len(data)
    for i, b in enumerate(data):
        out.append('2 %x %x' % (i == len(data) - 1, b))
    for end in range(1, len(data) + 1):
        now = 0
        for k, p, e, o in prog:
            if (not e or end == len(data)) and any(p.fullmatch(data, s, end) for s in range(end)):
                fired.add((tag, k))
                if o and seen >> k & 1:
                    stats['held'] += 1
                else:
                    now |= 1 << k
                seen |= 1 << k
        if now or end == len(data):
            stats['beats'] += 1
            stats['reports'] += bin(now).count('1')
            out.append('3 %x %x' % (end - 1, (end == len(data)) << 32 | seen << 16 | now))


# ---------------------------------------------------------------- hand-written rule sets
# '$' at the end of a rule is the flag end_only
WEB = [[(r'^(?:GET|POST|HEAD) /[^ ]* HTTP/1\.[01]', 0, 1),
        (r'\.\./', 0, 0),
        (r'(?:%[0-9a-fA-F]{2}){3}', 0, 1),
        (r'[^\x20-\x7e\r\n]', 0, 0)],
       [(r'^[Hh][Oo][Ss][Tt]: *[\w.-]+|\n[Hh][Oo][Ss][Tt]: *[\w.-]+', 0, 1),
        (r"'\s*[oO][rR]\s+\d+=\d+", 0, 0),
        (r'\r\n\r\n', 1, 0),
        (r'<script[^>]*>', 0, 0),
        (r'^\w+', 0, 0)]]
WEB_RECORDS = [b'GET /index.html HTTP/1.1\r\nHost: www.example.org\r\n\r\n',
               b'POST /a/../../etc HTTP/1.0\r\nhOST:x\r\n\r\nid=1\' or 1=1',
               b'HEAD /%41%2f%7E%20 HTTP/1.2', b' GET / HTTP/1.1', b'q=<script src=a><script>\x80\x00\xff',
               b"' OR  12=345 '\tor\n7=7", b'\r\n\r\n', b'x\r\n\r\n\r\n', b'\nhost:   a.b-c_d\nHost:', b'x Host: y', b'Host: y', b'%4%41%4g%aa%BB%cc%0']
TEXT = [[(r'[+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?', 1, 0),
         (r'\d{4}-(?:0[1-9]|1[0-2])-(?:0[1-9]|[12]\d|3[01])', 0, 0),
         (r'[\w.]+@\w+(?:\.\w+)+', 0, 0),
         (r'^#[0-9a-fA-F]{6}', 1, 0),
         (r'^ +|\t\t', 0, 0)],
        [(r'ACG[AT]{2,5}C|TATA[AT]A[AT]', 0, 0),
         (r'(?:25[0-5]|2[0-4]\d|1?\d?\d)(?:\.(?:25[0-5]|2[0-4]\d|1?\d?\d)){3}', 1, 1),
         (r'(?:ab|ba)*c', 0, 0),
         (r'^a|c+d', 0, 0)]]
TEXT_RECORDS = [b'-12.50e+3', b'on 2026-12-24, 1999-02-31, 2000-13-01', b'mail j.doe@site.co.uk now', b'#00fFa9', b'#00fFa',
                b'   x \t\t ', b'GATTACGATATC TATAAAT ACGAC', b'10.255.249.1', b'10.256.0.1', b'1.2.3', b'abbaabc bac c', b'aab ccd cd', b'7', b'.', b'1e']

for name, groups, recs in (('web', WEB, WEB_RECORDS), ('text', TEXT, TEXT_RECORDS)):
    load(groups)
    for d in recs:
        record(groups, d, name)
    for g, rules in enumerate(groups):
        for r in range(len(rules)):
            assert (name, g * R + r) in fired, 'rule never matches: %s' % rules[r][0]


# ---------------------------------------------------------------- random rule sets over a small alphabet
def expr(depth):
    k = rng.random()
    if depth == 0 or k < 0.25:
        return rng.choice(['a', 'b', 'c', 'd', '.', '[ab]', '[^a]', '[b-d]', r'\x64', 'ab', 'cd', 'bca'])
    if k < 0.55:
        return expr(depth - 1) + expr(depth - 1)
    if k < 0.75:
        return '(?:' + expr(depth - 1) + '|' + expr(depth - 1) + ')'
    return '(?:' + expr(depth - 1) + ')' + rng.choice(['*', '+', '?', '{2}', '{1,3}', '{2,}'])


for n in range(24):
    groups = []
    for g in range(E):
        rules, room = [], P
        while len(rules) < R:
            t = expr(rng.randint(1, 3))
            if rng.random() < 0.2:
                t = '^' + t if not compile_rule(t)['null'] else t
            if rng.random() < 0.2:
                t += '|' + rng.choice(['', '^']) + rng.choice(['ab', 'c', '[bd]a'])
            size = compile_rule(t)['n']
            if size > room:
                break
            room -= size
            rules.append((t, int(rng.random() < 0.25), int(rng.random() < 0.3)))
        groups.append(rules)
    load(groups)
    for _ in range(16):
        record(groups, bytes(rng.choice(b'aabbccdd\xe4') for _ in range(rng.randint(1, 16))), 'random')

out.append('0 %x 0' % len(out))
with open('rules.hex', 'w') as f:
    f.write('\n'.join(out) + '\n')
print(len(out), 'items', stats)
