"""Exercise the same first-map check on compressed diagnostics and actual binary exports."""
import csv
import sys
from pathlib import Path

import numpy as np

import route_guard as rg

if len(sys.argv) != 4:
    sys.exit("usage: check_interior.py ARCHIVE EVIDENCE OUT")
Y, E, outdir = map(Path, sys.argv[1:])
outdir.mkdir(exist_ok=True, parents=True)


def write(name, results):
    with (outdir/(name+".csv")).open("x", encoding="utf8", newline="") as out:
        w = csv.DictWriter(out,fieldnames=list(results[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(results)
    print(name, len(results), sum(r["decision"]=="review" for r in results))
    for r in results:
        if r["above_2m"] or float(r.get("reference_max_m",0))>3:
            print(r["test"], r["decision"], *(round(r[k],3) for k in ("p95_m","peak_m","peak_s","limit_m","drift_m")))


def data(n):
    return list(csv.DictReader((E/(n+".csv")).open(encoding="utf8")))


for name, rows in (("interior", data("paired") + data("challenge")),
                   ("interior_future", data("future")), ("interior_blind", data("blind"))):
    a = []
    for r in rows:
        if r["panel"] in ("long","end","near") or r["new_exported"]!="1":
            continue
        d=Y/r["panel"]
        n=r["test"]
        m=np.loadtxt(d/(n+".xyz.csv.gz"),delimiter=",",skiprows=1)[:,:4].tolist()
        result=rg.check_record(m, d/(n+"-0.gz"))
        a.append(dict(panel=r["panel"],test=n,reference_max_m=r["new_saved_max"],**result))
    write(name, a)
b=[]
for p in sorted((Y/"official").glob("*/*/details.gz")):
    run=p.parent
    if run.parent.name not in {"single", "workstation", "library", "library-live", "repeat1", "repeat4"}:
        continue
    if not (run/"map/places.bin").exists():
        continue
    b.append(dict(test=str(run.relative_to(Y/"official")),**rg.inspect_height(run)))
write("interior_live",b)
