"""Work out each part's JLCPCB rotation by matching KiCad pads to the EasyEDA/LCSC footprint of the same LCSC number.
Usage: check_rotation.py <geometry.json> <bom.csv> <cache dir>. Prints the angle to add to KiCad's rotation.
Footprint data: EasyEDA official library, https://easyeda.com (JLCEDA, https://lceda.cn); fetched on demand, not stored in this repository."""
import csv, json, os, subprocess, sys, collections
G = json.load(open(sys.argv[1])); C = sys.argv[3]; os.makedirs(C, exist_ok=True); out = {}
for q in csv.DictReader(open(sys.argv[2])):
    ref, l = q["Designator"].split(",")[0], q["LCSC Part #"]; f = os.path.join(C, l + ".json")
    if ref.startswith("RV"): continue
    if not os.path.exists(f): subprocess.run(["curl", "-sS", "-m", "20", "-o", f, f"https://easyeda.com/api/products/{l}/components?version=6.4.19.5"])
    try: pk = json.load(open(f))["result"]["packageDetail"]["dataStr"]
    except Exception as e: print(f"{ref:5s} {l:9s} no data"); continue
    E = collections.defaultdict(list); K = collections.defaultdict(list)
    for s in pk["shape"]:
        t = s.split("~")
        if t[0] == "PAD": E[t[8]].append((float(t[2]) * .254, float(t[3]) * .254))
    for p in G[ref]["pads"]: K[p[0]].append((p[2], p[3]))
    A = [(n, K[n][0], E[n][0]) for n in K if n in E and len(K[n]) == 1 == len(E[n])]
    if len(A) < 2: print(f"{ref:5s} {l:9s} pad names differ: KiCad {sorted(K)} EasyEDA {sorted(E)}"); continue
    m = [sum(a[i][j] for a in A) / len(A) for i, j in ((1, 0), (1, 1), (2, 0), (2, 1))]; res = []
    for d, (c, s) in {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}.items():     # EasyEDA part turned d degrees counter-clockwise, y down
        res.append((max(abs((e[0] - m[2]) * c + (e[1] - m[3]) * s - k[0] + m[0]) + abs(-(e[0] - m[2]) * s + (e[1] - m[3]) * c - k[1] + m[1]) for _, k, e in A), d))
    res.sort(); print(f"{ref:5s} {l:9s} add {res[0][1]:3d}  worst pad mismatch {res[0][0]:.2f} mm (next best {res[1][0]:.2f})  {q['Footprint']}")
