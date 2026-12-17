#!/usr/bin/env python3
"""Test-set size guard of the merge proof (tools/sidepod_merge_proof.sh): the set of a step may never shrink silently.

  sidepod_proof_count.py count <junit.xml>                     -> prints "<files> <tests>" (tests = every testcase: passed, failed, skipped, xfailed)
  sidepod_proof_count.py check <baseline.json> <step> <junit.xml>   -> prints the problems (nothing when the step holds its baseline); exit 1 on a problem
  sidepod_proof_count.py checkn <baseline.json> <step> <n>      -> same for a step that only has a case count (the gate)
  sidepod_proof_count.py write <baseline.json> <step> <junit.xml>   -> sets the baseline of the step to what the xml holds (a deliberate act, shown as a diff)
The baseline holds per step the minimum number of tests and the list of test files; fewer tests or a missing file is a problem."""
import json
import sys
import xml.etree.ElementTree as ET


def read(xml):
  files, tests = {}, 0
  for tc in ET.parse(xml).getroot().iter("testcase"):
    # classname is dotted module[.Class]: the module is the last part that starts with test_ (classes start with Test)
    cn = tc.get("classname") or ""
    parts = cn.split(".")
    mod = next((".".join(parts[:i]) for i in range(len(parts), 0, -1) if parts[i - 1].startswith("test_")), cn)
    files[mod.replace(".", "/") + ".py"] = files.get(mod.replace(".", "/") + ".py", 0) + 1
    tests += 1
  return files, tests


def main(a):
  if a[0] == "count":
    f, t = read(a[1]); print(len(f), t); return 0
  base = json.load(open(a[1])) if a[0] != "count" else {}
  if a[0] == "write":
    f, t = read(a[3]); base[a[2]] = {"min_tests": t, "files": sorted(f)}
    json.dump(base, open(a[1], "w"), indent=1, sort_keys=True); open(a[1], "a").write("\n"); return 0
  b = base.get(a[2])
  if b is None:
    print(f"no baseline for step {a[2]}"); return 1
  if a[0] == "checkn":
    n = int(a[3])
    if n < b["min_tests"]: print(f"{a[2]}: {n} cases, baseline minimum {b['min_tests']}"); return 1
    return 0
  f, t = read(a[3]); bad = []
  if t < b["min_tests"]: bad.append(f"{a[2]}: {t} tests collected, baseline minimum {b['min_tests']}")
  have = {x.rsplit("/", 1)[-1] for x in f}                       # by file name: a run started inside a test folder names its modules relative to it
  miss = sorted(x for x in b["files"] if x.rsplit("/", 1)[-1] not in have)
  if miss: bad.append(f"{a[2]}: {len(f)} test files, baseline {len(b['files'])}; missing: " + ", ".join(miss))
  print("\n".join(bad)); return 1 if bad else 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
