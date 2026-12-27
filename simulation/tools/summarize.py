#!/usr/bin/env python3
"""Means, 95 % confidence intervals and paired differences of lora_sim --csv files."""
import os, collections, csv, json, math, sys

def ci(x):
    m = sum(x) / len(x)
    return m, 1.96 * math.sqrt(sum((v - m) ** 2 for v in x) / (len(x) - 1) / len(x)) if len(x) > 1 else 0

def load(path):
    runs = collections.defaultdict(dict)
    with open(path) as f:
        for r in csv.DictReader(f):
            runs[int(r["seed"])][r["strategy"]] = {k: float(v) for k, v in r.items() if k not in ("map", "weather", "strategy")}
    return runs

out = {}
for path in sys.argv[1:]:
    runs, name = load(path), path.split("/")[-1].removesuffix(".csv")
    row = {"runs": len(runs)}
    for s in ("fixed", "documented", "adaptive"):
        v = [r[s] for r in runs.values()]
        p, pc = ci([r["pdr"] for r in v])
        d, dc = ci([r["degraded"] for r in v])
        row[s] = dict(pdr=round(p, 1), pdr_ci=round(pc, 1), degraded=round(d, 1), degraded_ci=round(dc, 1),
                      connected=round(ci([r["connected"] for r in v])[0], 1), latency=round(ci([r["latency_s"] for r in v])[0], 2),
                      driven=round(ci([r["driven_m"] for r in v])[0]), energy=round(ci([r["energy_wh"] for r in v])[0], 2),
                      duty=round(max(r["peak_duty"] for r in v), 2), pass90=round(100 * sum(r["pdr"] >= 90 for r in v) / len(v)))
    row["direct"] = round(ci([r["fixed"]["direct_pdr"] for r in runs.values()])[0], 1)
    for a, b in (("documented", "fixed"), ("adaptive", "fixed"), ("adaptive", "documented")):
        m, c = ci([r[a]["pdr"] - r[b]["pdr"] for r in runs.values()])
        row[f"{a}-{b}"] = [round(m, 1), round(c, 1)]
    out[name] = row
# Battery runtime in hours, copied by hand from `lora_sim --endurance`.
with open(os.path.join(os.path.dirname(__file__), "..", "web", "battery.json")) as f:
    out["BATTERY"] = json.load(f)
json.dump(out, sys.stdout, indent=1)
