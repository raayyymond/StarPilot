"""Side-by-side of three stored result directories against the acceptance numbers of design 10.1 (revision 4.4): every row is judged by the SAME `report.py`,
so the bar is the revision-4.4 bar in every column.  A row whose input the stored rows of an older harness do not carry reads `n/a (not recorded)`.

    python -m openpilot.starpilot.sidepod.tests.podcal_mc.side_by_side OUT.md LABEL1=DIR1 LABEL2=DIR2 LABEL3=DIR3
"""
import os
import sys

from openpilot.starpilot.sidepod.tests.podcal_mc import report


def tables(path):
  report.OUT = path
  out = {}
  for name, fn in report.SECTIONS:
    rows = report.load(name)
    if not rows:
      out[name] = None
      continue
    T, notes = report.Table(), []
    try:
      fn(rows, T, notes)
      report.recal_info(name, [r for r in rows if not r.get("error")], T)
    except Exception as e:                                   # a row that cannot be computed from older rows is a gap, not a crash
      T.add(f"{name}: report raised", "-", f"{type(e).__name__}: {e}", None)
    out[name] = T.rows
  return out


def verdict(res):
  return "FAIL" if res.startswith("FAIL") else res


def main():
  out_path, specs = sys.argv[1], [a.split("=", 1) for a in sys.argv[2:]]
  data = [(lab, tables(d)) for lab, d in specs]
  md = ["# R4e acceptance (design 10.1 revision 4.4): " + " | ".join(lab for lab, _ in specs), "",
        "Every column is judged by the same `report.py` against the revision-4.4 number in the `bar` column; the cell reads `RESULT: measured value` with the ids of the failing runs "
        "inside. `n/a` is a row with no verdict (reported, or an input the older rows do not carry).", "",
        "| row | bar | " + " | ".join(lab for lab, _ in specs) + " |", "|---|---|" + "---|" * len(specs)]
  counts = [dict(PASS=0, FAIL=0, na=0) for _ in specs]
  seen = set()
  for name, _ in report.SECTIONS:
    keys = []
    for _, d in data:
      for item, num, meas, res in (d[name] or []):
        if (name, item) not in seen:
          seen.add((name, item))
          keys.append((item, num))
    for item, num in keys:
      cells = []
      for k, (_, d) in enumerate(data):
        hit = next((r for r in (d[name] or []) if r[0] == item), None)
        if hit is None:
          cells.append("-")
          continue
        res = hit[3]
        counts[k]["PASS" if res == "PASS" else "FAIL" if res.startswith("FAIL") else "na"] += 1
        cells.append(f"{res}: {hit[2]}".replace("|", "/"))
      md.append(f"| {name}: {item.strip()} | {num} | " + " | ".join(cells) + " |")
  md += ["", "Rows by verdict (FAIL includes `FAILED (no case)`):", ""]
  for (lab, _), c in zip(specs, counts):
    md.append(f"- {lab}: PASS {c['PASS']}, FAIL {c['FAIL']}, no verdict {c['na']}")
  with open(out_path, "w") as f:
    f.write("\n".join(md) + "\n")
  print(f"wrote {out_path}")
  for (lab, _), c in zip(specs, counts):
    print(lab, c)


if __name__ == "__main__":
  main()
