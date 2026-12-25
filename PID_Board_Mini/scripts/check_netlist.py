"""Compare the KiCad netlist with the generator's intent. Usage: check_netlist.py <netlist.sexpr> <expected.json>"""
import json, re, sys
s = open(sys.argv[1]).read(); exp = json.load(open(sys.argv[2]))
got = {}
for b in re.split(r'\n\t\t\(net\b', s)[1:]:
    n = re.search(r'\(name "([^"]*)"', b).group(1)
    got[n] = {f"{r}.{p}" for r, p in re.findall(r'\(ref "([^"]+)"\)\s*\(pin "([^"]+)"', b)}
real = {n: v for n, v in got.items() if not n.startswith("unconnected-")}
bad = 0
by_nodes = {frozenset(v): n for n, v in real.items()}
for n, v in exp.items():
    if frozenset(v) not in by_nodes:
        bad += 1; near = max(real, key=lambda k: len(real[k] & set(v)))
        print("MISMATCH", n, "missing", sorted(set(v) - real[near]), "extra", sorted(real[near] - set(v)))
    elif "~" not in n and by_nodes[frozenset(v)] != n:
        bad += 1; print("NAME", n, "->", by_nodes[frozenset(v)])
print("expected", len(exp), "kicad", len(real), "problems", bad)
sys.exit(bool(bad or len(exp) != len(real)))
