"""Quick look at placement.json. Usage: draw_placement.py <geometry.json> <out.png>"""
import json, os, sys
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
G = json.load(open(sys.argv[1])); P = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "placement.json")))
f, a = plt.subplots(figsize=(13, 13)); nets = {}
for r, (x, y, t) in P.items():
    c, s = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}[t]; R = lambda u, v: (x + u * c + v * s, y - u * s + v * c)
    p, q = R(*G[r]["box"][:2]), R(*G[r]["box"][2:])
    col = {"R": "#cfe3ff", "C": "#ffe2bd", "U": "#d5d5d5", "T": "#fff59a"}.get(r[0], "#d8f0d0")
    a.add_patch(plt.Rectangle((min(p[0], q[0]), min(p[1], q[1])), abs(p[0] - q[0]), abs(p[1] - q[1]), fc=col, ec="k", lw=.5))
    a.text((p[0] + q[0]) / 2, (p[1] + q[1]) / 2, r, ha="center", va="center", fontsize=6)
    for n in G[r]["pads"]:
        nets.setdefault(n[1], []).append(R(n[2], n[3]))
for n, v in nets.items():
    if n and n not in ("GND", "+5VA", "+3V3", "+5V", "VG") and len(v) > 1:
        u = [v[0]]; w = v[1:]
        while w:
            i, j = min(((i, j) for i in range(len(u)) for j in range(len(w))), key=lambda k: abs(u[k[0]][0] - w[k[1]][0]) + abs(u[k[0]][1] - w[k[1]][1]))
            a.plot(*zip(u[i], w[j]), lw=.4, c="r", alpha=.6); u.append(w.pop(j))
a.set_xlim(-25.5, 25.5); a.set_ylim(25.5, -25.5); a.set_aspect("equal"); a.add_patch(plt.Rectangle((-25, -25), 50, 50, fill=False)); plt.tight_layout(); plt.savefig(sys.argv[2], dpi=75)
