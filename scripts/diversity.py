#!/usr/bin/env python3
"""Objective diversity of the suite: the Vendi score (Friedman & Dieng, 2023).

Each benchmark becomes a feature vector on FIXED scales, so scores are comparable across
iterations:
  size     (log10(atoms) - 2) / 5             100 atoms -> 0, 10M atoms -> 1
  depth    log2(1 + logic_depth) / log2(65)   0 -> 0, 64 levels -> 1
  mix      (LUT, FF, adder, RAM) share of non-IO atoms     / sqrt(2)
  mult     log10(1 + 1000 * mults / atoms) / 3   none -> 0, 1 per 1000 atoms -> 0.1, 1 per 100 -> 0.35
  fanout   log2(avg_fanout) / 4               1 -> 0, 16 -> 1
  domain   one more group: distance 1 between different domains, 0 within one
The multiplier axis is a log density because one multiplier atom stands for a whole DSP block: even
a multiplier-dominated systolic array has under 1% multiplier atoms, invisible in a linear share.
Similarity is a weighted MIXTURE of per-group kernels, so size dominates automatically:
  k(a, b) = sum_g W_g k_g(a, b) / sum_g W_g
  W: size 6, depth 1, mix 1, mult 1, fanout 1, domain 0.5 (domain = half of each other axis)
  k_g = exp(-|x_a,g - x_b,g|^2 / (2 SIGMA_g^2)); SIGMA_size = 0.1 (one decade of atoms = 0.2
  apart, k = 0.14), other groups 0.35; k_domain = 1 for the same domain, 0 otherwise.
Two designs of the same size keep k >= 6/10.5 however different they are otherwise, so new
benchmarks gain the most by covering a size the suite lacks.
The per-axis report uses the unweighted features.
Vendi = exp(-sum_i l_i log l_i), with l_i the eigenvalues of K / n. It runs from 1 (all
identical) to n (all completely different). Vendi / n is the relative diversity in (0, 1].

Usage:
  diversity.py                     report (overall + per-group relative Vendi)
  diversity.py --suggest [K]       the K feature profiles whose addition raises Vendi most
  diversity.py --candidate JSON    predicted Vendi gain of a planned design, e.g.
      '{"atoms": 2e6, "logic_depth": 12, "mix": [0.5, 0.35, 0.1, 0.05],
        "mults": 2000, "avg_fanout": 3, "domain": "Genomics"}'
      (mults is a count and defaults to 0)
Metrics come from the quick Yosys generic synthesis (scripts/synth.sh); no place & route.
"""
import glob, json, math, os, sys
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIGMA = 0.35
GROUPS = {"size": [0], "depth": [1], "mix": [2, 3, 4, 5], "fanout": [6], "mult": [7]}
NF = 8
W = {"size": 6.0, "depth": 1.0, "mix": 1.0, "fanout": 1.0, "mult": 1.0}    # group weights in the mixture kernel
W_DOM = 0.5                                                    # domain: half of each other axis
SIG = {"size": 0.1, "depth": SIGMA, "mix": SIGMA, "fanout": SIGMA, "mult": SIGMA}
R2 = math.sqrt(2)


def features(atoms, depth, mix, fanout, mults=0):
    size = min(max((math.log10(max(atoms, 1)) - 2) / 5, 0), 1)
    dep = min(math.log2(1 + depth) / math.log2(65), 1)
    fo = min(max(math.log2(max(fanout, 1)) / 4, 0), 1)
    mu = min(math.log10(1 + 1000 * mults / max(atoms, 1)) / 3, 1)
    m = np.asarray(mix, float); m = m / m.sum() if m.sum() else m
    return np.concatenate([[size, dep], m / R2, [fo, mu]])


def from_results(r):
    mix = [r.get("luts", 0), r.get("ffs", 0), r.get("adders", 0), r.get("ram_slices", 0)]
    return features(r["atoms"], r.get("logic_depth", 0), mix, r.get("avg_fanout", 2),
                    r.get("mults", 0))


def load():
    X, dom, names = [], [], []
    for d in sorted(glob.glob(os.path.join(ROOT, "benchmarks", "*"))):
        mp, rp = os.path.join(d, "meta.json"), os.path.join(d, "results.json")
        if not (os.path.exists(mp) and os.path.exists(rp)): continue
        m, r = json.load(open(mp)), json.load(open(rp))
        if r.get("status") != "ok" or "atoms" not in r: continue
        X.append(from_results(r)); dom.append(m["domain"]); names.append(m["name"])
    return np.array(X), dom, names


def rbf(Z, sigma):
    d2 = ((Z[:, None, :] - Z[None, :, :]) ** 2).sum(-1)
    return np.exp(-d2 / (2 * sigma ** 2))


def kernel(X, dom, cols=None):
    """Mixture kernel over all groups (+ domain); with cols, the plain kernel of one group."""
    if cols is not None:
        g = next((g for g, c in GROUPS.items() if c == cols), None)
        return rbf(X[:, cols], SIG.get(g, SIGMA))
    K = sum(W[g] * rbf(X[:, c], SIG[g]) for g, c in GROUPS.items())
    tot = sum(W.values())
    if dom is not None:
        K = K + W_DOM * np.array([[a == b for b in dom] for a in dom], float)
        tot += W_DOM
    return K / tot


def vendi(K):
    lam = np.linalg.eigvalsh(K / K.shape[0])
    lam = lam[lam > 1e-12]
    return float(np.exp(-(lam * np.log(lam)).sum()))


def report(X, dom, names):
    n = len(names)
    if n == 0:
        print("diversity: no benchmarks yet"); return {}
    v = vendi(kernel(X, dom))
    out = {"n": n, "vendi": v, "relative": v / n}
    print(f"diversity: Vendi = {v:.2f} effective benchmarks of {n}  (relative {v / n:.3f})")
    parts = []
    for g, cols in GROUPS.items():
        vg = vendi(kernel(X, None, cols)); out[g] = vg / n
        parts.append(f"{g} {vg / n:.2f}")
    _, cnt = np.unique(dom, return_counts=True); p = cnt / n
    out["domain"] = float(np.exp(-(p * np.log(p)).sum())) / n
    parts.append(f"domain {out['domain']:.2f}")
    print("  per-axis relative Vendi (low = collapsed axis): " + ", ".join(parts))
    return out


def gain(X, dom, x, d):
    base = vendi(kernel(X, dom)) if len(X) else 0.0
    return vendi(kernel(np.vstack([X, x[None]]) if len(X) else x[None], dom + [d])) - base


def sample_profile(rng):
    """A random but realistic design profile (ranges seen in real RTL on this arch)."""
    mix = np.array([rng.uniform(0.25, 0.75), rng.uniform(0.05, 0.6),
                    rng.uniform(0, 0.35), rng.uniform(0, 0.3) * (rng.random() < 0.6)])
    atoms = 10 ** rng.uniform(3, 7)                             # 1k .. 10M atoms
    mults = round(atoms * 10 ** rng.uniform(-4, -1.5)) if rng.random() < 0.6 else 0   # up to 1 per 32
    return (atoms,
            int(round(2 ** rng.uniform(1.6, 5.4))) - 1,         # 2 .. 41 LUT levels
            mix / mix.sum(), 2 ** rng.uniform(1, 3),            # fanout 2 .. 8
            mults)


def suggest(X, dom, k=3, samples=3000, seed=0):
    """Greedy batch: best profile, add it, best next profile, ... (gives k distinct directions)."""
    rng = np.random.default_rng(seed)
    cands = [sample_profile(rng) for _ in range(samples)]
    feats = [features(*c) for c in cands]
    X, dom = (X.copy() if len(X) else np.zeros((0, NF))), list(dom)
    print(f"top {k} target profiles (greedy, new domain assumed):")
    for _ in range(k):
        g = [gain(X, dom, f, "<new domain>") for f in feats]
        i = int(np.argmax(g)); atoms, depth, mix, fo, mults = cands[i]
        print(f"  {g[i]:+.2f} Vendi: ~{atoms:,.0f} atoms, depth ~{depth}, atoms LUT/FF/adder/RAM "
              f"{mix[0]:.0%}/{mix[1]:.0%}/{mix[2]:.0%}/{mix[3]:.0%}, ~{mults:,} multipliers, fanout ~{fo:.1f}")
        X = np.vstack([X, feats[i][None]]); dom.append(f"<new {_}>")


def main():
    X, dom, names = load()
    if len(sys.argv) > 1 and sys.argv[1] == "--suggest":
        report(X, dom, names); suggest(X, dom, int(sys.argv[2]) if len(sys.argv) > 2 else 3)
    elif len(sys.argv) > 2 and sys.argv[1] == "--candidate":
        c = json.loads(sys.argv[2])
        x = features(c["atoms"], c["logic_depth"], c["mix"], c.get("avg_fanout", 3), c.get("mults", 0))
        print(f"predicted Vendi gain: {gain(X, dom, x, c.get('domain', '<new domain>')):+.3f}")
    else:
        report(X, dom, names)


if __name__ == "__main__":
    main()
