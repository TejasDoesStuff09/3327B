#!/usr/bin/env python3
"""Fit V = kS*sign(v) + kV*v + kA*a from a test_session CSV log. (Written by Claude, see AI_CHANGELOG.md)

Usage: python3 data/fit_ksvka.py data/drive_log_12_2.csv
Units: V in volts, v in in/s, a in in/s^2.  No numpy needed.
"""
import csv, math, sys

WHEEL_DIAMETER = 2.01      # inches, same as localizer.cpp
WHEEL_OFFSET_LEFT = -1.0   # inches
VERT_SIGN = -1.0
MIN_SPEED = 2.0            # in/s, drop near-stationary samples (sign(0) is meaningless)
MIN_VOLTS = 0.3            # drop coasting samples: stick released, motors not being driven
MAX_SIDE_DIFF = 2.0        # volts, drop turning samples (left and right differ)

def load(path):
    lines = [l.strip() for l in open(path) if l.strip() and not l.startswith("=====")]
    R = list(csv.DictReader(lines))
    t = [int(r["ms"]) / 1000 for r in R]
    pos = [0.0]
    for p, r in zip(R, R[1:]):
        wheel = VERT_SIGN * (int(r["vert_centideg"]) - int(p["vert_centideg"])) / 100 / 360 * math.pi * WHEEL_DIAMETER
        dtheta = -math.radians(float(r["imu_rotation_deg"]) - float(p["imu_rotation_deg"]))
        pos.append(pos[-1] + wheel + WHEEL_OFFSET_LEFT * dtheta)
    return R, t, pos

def solve(A, b):
    """Gaussian elimination with pivoting."""
    n = len(b)
    M = [row[:] + [v] for row, v in zip(A, b)]
    for c in range(n):
        p = max(range(c, n), key=lambda i: abs(M[i][c]))
        M[c], M[p] = M[p], M[c]
        for i in range(c + 1, n):
            f = M[i][c] / M[c][c]
            M[i] = [x - f * y for x, y in zip(M[i], M[c])]
    x = [0.0] * n
    for i in reversed(range(n)):
        x[i] = (M[i][n] - sum(M[i][j] * x[j] for j in range(i + 1, n))) / M[i][i]
    return x

def smooth(t, pos, i, half):
    """Least-squares parabola through the samples around i: returns velocity and acceleration at i."""
    xs = [t[j] - t[i] for j in range(i - half, i + half + 1)]
    ys = [pos[j] for j in range(i - half, i + half + 1)]
    A = [[sum(x ** (r + c) for x in xs) for c in range(3)] for r in range(3)]
    b = [sum(y * x ** r for x, y in zip(xs, ys)) for r in range(3)]
    c0, c1, c2 = solve(A, b)
    return c1, 2 * c2

def samples(R, t, pos, half, lag, keep=lambda tag, v, V: True):
    """lag: how many 20 ms rows the motion trails the logged voltage."""
    out = []
    for i in range(half, len(R) - half):
        j = i - lag
        if j < 0: continue
        vl, vr = int(R[j]["voltL_mV"]) / 1000, int(R[j]["voltR_mV"]) / 1000
        V = (vl + vr) / 2
        if abs(vl - vr) > MAX_SIDE_DIFF or abs(V) < MIN_VOLTS: continue
        v, a = smooth(t, pos, i, half)
        if abs(v) < MIN_SPEED or not keep(int(R[i]["tag"]), v, V): continue
        out.append((v, a, math.copysign(1, v), V))
    return out

def fit(S):
    """Normal equations with columns x1=v, x2=a, s=sign(v) and theta = (kV, kA, kS)."""
    A = [[sum(r[p] * r[q] for r in S) for q in range(3)] for p in range(3)]
    b = [sum(r[p] * r[3] for r in S) for p in range(3)]
    return solve(A, b)

def fit_qr(S):
    """Independent check: Gram-Schmidt QR instead of the normal equations."""
    cols = [[r[k] for r in S] for k in range(3)]
    Q, Rm = [], [[0.0] * 3 for _ in range(3)]
    for k in range(3):
        u = cols[k][:]
        for m, q in enumerate(Q):
            Rm[m][k] = sum(x * y for x, y in zip(q, u))
            u = [x - Rm[m][k] * y for x, y in zip(u, q)]
        Rm[k][k] = math.sqrt(sum(x * x for x in u))
        Q.append([x / Rm[k][k] for x in u])
    d = [sum(q[i] * S[i][3] for i in range(len(S))) for q in Q]
    return solve(Rm, d)

def stats(S, th):
    res = [r[3] - sum(th[k] * r[k] for k in range(3)) for r in S]
    mean = sum(r[3] for r in S) / len(S)
    ss = sum(e * e for e in res)
    return math.sqrt(ss / len(S)), 1 - ss / sum((r[3] - mean) ** 2 for r in S)

def show(name, S):
    th = fit(S)
    rmse, r2 = stats(S, th)
    print(f"{name:26s} n={len(S):5d}  kS={th[2]:6.3f}  kV={th[0]:.4f}  kA={th[1]:.4f}  rmse={rmse:.3f} V  R2={r2:.4f}")

if __name__ == "__main__":
    R, t, pos = load(sys.argv[1])
    print("-- how the answer depends on smoothing window and voltage->motion lag")
    for half in (3, 5, 8):
        for lag in (0, 1, 2, 3, 4):
            show(f"window +/-{half*20}ms lag {lag*20}ms", samples(R, t, pos, half, lag))
    best = 0   # chosen with held-out (contiguous block) validation, together with the +/-160 ms window
    S = samples(R, t, pos, 8, best)
    print("\n-- main fit (window +/-160ms, lag 0ms)")
    show("all", S)
    print("QR check  (kV, kA, kS):", ["%.6f" % x for x in fit_qr(S)])
    print("normal eq (kV, kA, kS):", ["%.6f" % x for x in fit(S)])
    show("forward only", samples(R, t, pos, 8, best, lambda g, v, V: v > 0))
    show("reverse only", samples(R, t, pos, 8, best, lambda g, v, V: v < 0))
    show("driving (V same sign as v)", samples(R, t, pos, 8, best, lambda g, v, V: v * V > 0))
    for g in (1, 2, 3, 4):
        show(f"without tag {g}", samples(R, t, pos, 8, best, lambda tag, v, V: tag != g))
    print("max speed seen: %.1f in/s" % max(abs(s[0]) for s in S))
