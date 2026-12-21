"""Check the replay from the repository root and extract the ZO passage contrast."""
import csv
import hashlib
import json
from pathlib import Path

folder = Path(__file__).parent/"replay"
protocol = json.loads((folder/"protocol.json").read_text())
for name,expected in protocol["inputs"].items():
    assert hashlib.sha256(Path(name).read_bytes()).hexdigest()==expected
rows = list(csv.DictReader((folder/"paired.csv").open()))
assert len(rows)==360
assert len({tuple(r[k] for k in ("scene","backend","method","nominal","joint","progress")) for r in rows})==360
assert sum(r["first"]=="08" for r in rows)==180
assert all(r["archived_slice"]==r["slice_success_"+r["nominal"]] and
           r["archived_total"]==r["success_"+r["nominal"]] for r in rows)
assert all(r["success_08"]==r["success_10"] for r in rows)
changes = [r for r in rows if r["slice_success_08"]!=r["slice_success_10"]]
assert len(changes)==7 and all(r["joint"]=="3" and r["backend"]=="zo" and r["nominal"]=="10"
                               and r["method"]=="reliability" and r["fallback_status_08"]=="success"
                               and r["slice_success_10"]=="True" for r in changes)
print("360 unique pairs, matched archived outcomes, 0 total changes, 7 slice gains")
for nominal in ("08","10"):
    group = [r for r in rows if r["nominal"]==nominal and r["scene"]=="rectangle_passage_01"
             and r["method"]=="reliability" and r["backend"]=="zo"]
    print("ZO passage nominal",nominal,"total recoveries by joint",
          [sum(r["success_10"]=="True" for r in group if r["joint"]==j) for j in ("1","2","3")])
