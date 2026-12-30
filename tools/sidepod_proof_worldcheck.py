#!/usr/bin/env python3
"""World check of the merge proof (tools/sidepod_merge_proof.sh): did the pod log of every world with pods really record?

  sidepod_proof_worldcheck.py <basetemp of the world run>     -> one line with the factory record count of each world; exit 1 when a count is zero

The worlds with pods come from worldpool.CONFIGS and the record's jig id from tokens.FACTORY_JIG (both loaded from this checkout by path: no built library
is needed). The pod log is what the world's own Result holds (`<basetemp>/world_<name>/result.pickle`)."""
import importlib.util
import pickle
import sys
from pathlib import Path

ISOLATION = Path(__file__).resolve().parent.parent / "openpilot/starpilot/sidepod/tests/isolation"


def load(name: str):
  spec = importlib.util.spec_from_file_location(name, ISOLATION / f"{name}.py")
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


def main(base: str) -> int:
  sys.dont_write_bytecode = True
  jig = load("tokens").FACTORY_JIG.encode()
  worlds = [name for name, kw in load("worldpool").CONFIGS.items() if kw["pods"]]
  bad, found = not worlds, []
  for name in worlds:
    try:
      with open(Path(base) / f"world_{name}" / "result.pickle", "rb") as f:
        count = pickle.load(f)["result"]["pod_log_text"].count(jig)
    except Exception as e:  # noqa: BLE001 - no result, a failed world or a broken file: the run proves nothing
      found.append(f"{name}: no result ({type(e).__name__})")
      bad = True
      continue
    found.append(f"{name}: factory record x{count}{'' if count else ' -> FAILED'}")
    bad = bad or not count
  print("pod log check: " + "; ".join(found))
  return 1 if bad else 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1]))
