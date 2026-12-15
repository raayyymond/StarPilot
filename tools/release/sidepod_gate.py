#!/usr/bin/env python3
"""The content gate of the sidepod release (package R8): an ALLOW-LIST, not a block-list.

`check_tree(root, ...)` returns a list of problems "CODE: detail" for a built release tree (empty = pass).  Codes:

  ENV-UNCLASSIFIED:<name>   the sidepod code names an environment variable that is not in the policy (the scan finds every os.environ / os.getenv /
                            env.get / getenv read and every quoted name with a policy prefix, resolving constants such as LATENCY_BUDGET_ENV)
  ENV-UNRESOLVED            a read whose name cannot be resolved (add it to policy cxx_symbols or write it as a literal)
  ENV-UNGATED:<name>        a development-only variable read without release.dev_env / dev_environ in the enclosing function (C++ and shell: any read)
  ENV-TEST-ONLY:<name>      a test-only variable named outside the files its policy entry allows
  PATH:<id>                 a file that must not ship (policy forbidden_paths; id "tests" = any test file outside keep_tests)
  BIN:<token>               a development token (or a development variable name) inside a binary
  EXPERIMENTAL              a use of the 0x7000+ message types outside their definition
  PRODUCT:<detail>          message-library products inconsistent (.a shipped, .so missing or not aarch64)
  REL:<detail>              release record / firmware slot / receipt / blob-size problems
"""
import argparse
import ast
import fnmatch
import importlib.util
import json
import os
import re
import subprocess
import sys

sys.dont_write_bytecode = True                          # loading modules of the tree being checked must not leave .pyc in it
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC_ROOT = HERE.parents[1]
POLICY_FILE = HERE / "sidepod_release_policy.json"
HELPERS = ("dev_env", "dev_environ")
ENV_LIKE = ("env", "environ", "environment")
CXX_EXT = (".cc", ".cpp", ".h", ".hpp", ".hh")


def load_policy(path=POLICY_FILE):
  return json.loads(Path(path).read_text())


def load_module(path, name):
  spec = importlib.util.spec_from_file_location(name, path)
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


def glob_re(pattern):
  out, i = "", 0
  while i < len(pattern):
    if pattern.startswith("**/", i):
      out, i = out + "(?:.*/)?", i + 3
    elif pattern.startswith("/**", i) and i + 3 == len(pattern):
      out, i = out + "/.*", i + 3
    elif pattern[i] == "*":
      out, i = out + "[^/]*", i + 1
    else:
      out, i = out + re.escape(pattern[i]), i + 1
  return re.compile("^" + out + "$")


def matches(rel, globs):
  return any(glob_re(g).match(rel) for g in globs)


def all_files(root):
  root = Path(root)
  for dirpath, dirs, files in os.walk(root):
    dirs[:] = [d for d in dirs if d != ".git"]
    for f in files:
      p = Path(dirpath) / f
      yield p.relative_to(root).as_posix()
    for d in dirs:                                  # an empty directory is not a file, but a symlinked one is
      p = Path(dirpath) / d
      if p.is_symlink():
        yield p.relative_to(root).as_posix()


def sidepod_files(root, policy, include_tests):
  base = policy["scan_root"] + "/"
  for rel in all_files(root):
    if not rel.startswith(base) or "__pycache__" in rel.split("/"):
      continue
    if not include_tests and "tests" in rel.split("/"):
      continue
    yield rel


# ---------------------------------------------------------------- environment-variable scan
class Read:
  def __init__(self, name, rel, line, kind, gated=False):
    self.name, self.rel, self.line, self.kind, self.gated = name, rel, line, kind, gated

  def where(self):
    return f"{self.rel}:{self.line}"


def _is_environ(n):
  return (isinstance(n, ast.Attribute) and n.attr == "environ" and isinstance(n.value, ast.Name) and n.value.id == "os") or (isinstance(n, ast.Name) and n.id == "environ")


def _callee(n):
  return n.id if isinstance(n, ast.Name) else n.attr if isinstance(n, ast.Attribute) else None


def py_constants(trees):
  """identifier -> set of string values of module-level `NAME = "string"` assignments over all scanned modules."""
  table = {}
  for tree in trees.values():
    for node in tree.body:
      targets = node.targets if isinstance(node, ast.Assign) else [node.target] if isinstance(node, ast.AnnAssign) else []
      if isinstance(getattr(node, "value", None), ast.Constant) and isinstance(node.value.value, str):
        for t in targets:
          if isinstance(t, ast.Name):
            table.setdefault(t.id, set()).add(node.value.value)
  return table


def scan_python(rel, tree, consts, prefix_re):
  reads = []
  helper_scopes = set()
  for node in ast.walk(tree):
    if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
      if any(isinstance(c, ast.Call) and _callee(c.func) in HELPERS for c in ast.walk(node)):
        helper_scopes.add(node)

  def names_of(arg):
    if isinstance(arg, ast.Constant) and isinstance(arg.value, str):
      return {arg.value}
    ident = _callee(arg) if isinstance(arg, (ast.Name, ast.Attribute)) else None
    return set(consts.get(ident, ())) if ident else set()

  def add(arg, node, kind, scopes):
    names = names_of(arg)
    if not names:
      reads.append(Read("<unresolved>", rel, node.lineno, kind))
    for n in names:
      reads.append(Read(n, rel, node.lineno, kind, gated=any(s in helper_scopes for s in scopes)))

  def visit(node, scopes):
    if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
      scopes = scopes + [node]
    if isinstance(node, ast.Call) and node.args:
      f = node.func
      if _callee(f) == "dev_env":
        add(node.args[0], node, "helper", scopes)
      elif isinstance(f, ast.Attribute):
        if (_is_environ(f.value) and f.attr in ("get", "pop", "setdefault")) or (f.attr == "getenv" and isinstance(f.value, ast.Name) and f.value.id == "os") \
           or (f.attr == "get" and isinstance(f.value, ast.Name) and f.value.id in ENV_LIKE):
          add(node.args[0], node, "raw", scopes)
      elif isinstance(f, ast.Name) and f.id == "getenv":
        add(node.args[0], node, "raw", scopes)
    elif isinstance(node, ast.Subscript) and _is_environ(node.value):
      add(node.slice, node, "raw", scopes)
    elif isinstance(node, ast.Compare) and any(isinstance(o, ast.In) for o in node.ops) and any(_is_environ(c) for c in node.comparators):
      add(node.left, node, "raw", scopes)
    elif isinstance(node, ast.Constant) and isinstance(node.value, str) and prefix_re.match(node.value):
      reads.append(Read(node.value, rel, node.lineno, "literal"))
    for child in ast.iter_child_nodes(node):
      visit(child, scopes)

  visit(tree, [])
  return reads


def scan_text(rel, text, policy, prefix_re):
  """C++ getenv calls and shell $NAME reads; quoted names with a policy prefix in either."""
  reads = []
  rx = re.compile(r"getenv\s*\(\s*([^)]*?)\s*\)")
  for m in rx.finditer(text):
    arg, line = m.group(1), text.count("\n", 0, m.start()) + 1
    lit = re.fullmatch(r'"([^"]*)"', arg)
    name = lit.group(1) if lit else policy["cxx_symbols"].get(arg)
    reads.append(Read(name or "<unresolved>", rel, line, "cxx"))
  for m in re.finditer(r'"([A-Z][A-Z0-9_]*)"', text):
    if prefix_re.match(m.group(1)):
      reads.append(Read(m.group(1), rel, text.count("\n", 0, m.start()) + 1, "literal"))
  for m in re.finditer(r"\$\{?([A-Z][A-Z0-9_]*)", text) if rel.endswith((".sh", "Makefile")) else []:
    if prefix_re.match(m.group(1)):
      reads.append(Read(m.group(1), rel, text.count("\n", 0, m.start()) + 1, "shell"))
  return reads


def scan_env(root, policy, include_tests=False):
  prefix_re = re.compile("^(?:" + "|".join(re.escape(p) for p in policy["name_prefixes"]) + ")[A-Z0-9_]*$")
  trees, texts = {}, {}
  for rel in sidepod_files(root, policy, include_tests):
    p = Path(root) / rel
    if p.is_symlink() or not p.is_file():
      continue
    name = p.name
    try:
      if name.endswith(".py") or name in ("SConscript", "SConstruct"):
        trees[rel] = ast.parse(p.read_text(), filename=rel)
      elif name.endswith(CXX_EXT + (".sh",)) or name == "Makefile":
        texts[rel] = p.read_text(errors="replace")
    except (SyntaxError, ValueError):
      trees[rel] = ast.Module(body=[], type_ignores=[])
  consts = py_constants(trees)
  reads = []
  for rel, tree in trees.items():
    reads += scan_python(rel, tree, consts, prefix_re)
  for rel, text in texts.items():
    reads += scan_text(rel, text, policy, prefix_re)
  return reads


def check_env(root, policy, release_tree):
  """Problems of the environment-variable allow-list. `release_tree`: every file present is scanned (tests only where a policy entry allows them); a source tree is
  scanned without its tests, which never ship."""
  problems = []
  env = policy["env"]
  for r in scan_env(root, policy, include_tests=release_tree):
    if r.name in policy["non_env_tokens"]:
      continue
    in_tests = "tests" in r.rel.split("/")
    if r.name == "<unresolved>":
      if r.kind != "literal" and not (in_tests and not release_tree):
        problems.append(f"ENV-UNRESOLVED: {r.where()}")
      continue
    entry = env.get(r.name)
    if entry is None:
      problems.append(f"ENV-UNCLASSIFIED:{r.name} {r.where()}")
    elif entry["class"] == "development-only":
      if r.kind in ("cxx", "shell") or (r.kind == "raw" and not r.gated):
        problems.append(f"ENV-UNGATED:{r.name} {r.where()}")
    elif entry["class"] == "test-only":
      allowed = matches(r.rel, entry.get("allowed_in", []))
      if not allowed and not (in_tests and not release_tree):
        problems.append(f"ENV-TEST-ONLY:{r.name} {r.where()}")
  return problems


# ---------------------------------------------------------------- paths, binaries, experimental symbols
def forbidden_path_problems(rel_files, policy):
  keep = policy["keep_tests"]
  out = []
  for rel in rel_files:
    for item in policy["forbidden_paths"]:
      if matches(rel, item["globs"]) and not (item.get("except") == "keep_tests" and matches(rel, keep)):
        out.append(f"PATH:{item['id']} {rel}")
        break
  return out


def stripped_paths(rel_files, policy):
  return [rel for rel in rel_files if forbidden_path_problems([rel], policy)]


def binary_tokens(root, policy):
  tokens = list(policy["binary_tokens"]) + [n for n, e in policy["env"].items() if e["class"] != "ships"]
  api = Path(root) / policy["scan_root"] / "track/native/src/testapi.cpp"
  if api.is_file():                                  # every function of the leaf test ABI by name
    tokens += re.findall(r"^TAPI\s+[\w\s\*]+?\b(\w+)\s*\(", api.read_text(errors="replace"), re.M)
  return sorted(set(tokens))


def is_binary(path):
  with open(path, "rb") as f:
    return b"\0" in f.read(8192)


def binary_problems(root, policy):
  tokens = [t.encode() for t in binary_tokens(root, policy)]
  out = []
  for rel in sidepod_files(root, policy, include_tests=True):
    p = Path(root) / rel
    if p.is_symlink() or not p.is_file() or not is_binary(p):
      continue
    data = p.read_bytes()
    out += [f"BIN:{t.decode()} {rel}" for t in tokens if t in data]
  return out


def experimental_problems(root, policy):
  tok, defined = policy["experimental_symbol"]["token"], policy["experimental_symbol"]["defined_in"]
  out = []
  for rel in sidepod_files(root, policy, include_tests=True):
    if rel == defined or not rel.endswith(CXX_EXT):
      continue
    if tok in (Path(root) / rel).read_text(errors="replace"):
      out.append(f"EXPERIMENTAL {rel}")
  return out


# ---------------------------------------------------------------- products, release record, receipt
def product_problems(root, policy, device):
  root, p, out = Path(root), policy["message_library_products"], []
  for rel in p["removed"]:
    if (root / rel).exists():
      out.append(f"PRODUCT:{rel} is shipped (the .a files are deleted, build_release.sh:70)")
  for rel in p["shipped"]:
    f = root / rel
    if not f.is_file():
      if device:
        out.append(f"PRODUCT:{rel} missing")
    elif device and f.read_bytes()[:20] != b"\x7fELF\x02\x01\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x03\x00\xb7\x00":
      out.append(f"PRODUCT:{rel} is not an aarch64 shared object")
  for rel in all_files(root):
    if rel.endswith(".a"):
      out.append(f"PRODUCT:{rel} is a static library")
  return out


def release_problems(root, policy, device, publish):
  root = Path(root)
  rel_mod = load_module(root / policy["scan_root"] / "release.py", "sidepod_release_switch")
  out = []
  f = root / rel_mod.RELEASE_FILE
  try:
    d = json.loads(f.read_text())
  except (OSError, ValueError):
    return [f"REL:{rel_mod.RELEASE_FILE} missing or unreadable"]
  out += [f"REL:{rel_mod.RELEASE_FILE} {x}" for x in rel_mod.structure_problems(d)]
  if rel_mod.read_release(root) is None:
    out.append("REL:is_release() is false (a listed file is missing or does not hash as recorded)")
  if not (root / "prebuilt").is_file():
    out.append("REL:prebuilt marker missing")
  listed = d.get("files", {}) if isinstance(d, dict) else {}
  for rel in policy["required_binaries"] if device else []:
    if rel not in listed:
      out.append(f"REL:required binary {rel} is not recorded in {rel_mod.RELEASE_FILE}")
  fw = policy["firmware_dir"]
  vf = root / fw / "pod_versions.json"
  if not vf.is_file():
    out.append(f"REL:firmware slot {fw}/pod_versions.json missing")
  elif f"{fw}/pod_versions.json" not in listed:
    out.append("REL:pod_versions.json is not recorded in the release file")
  else:
    try:
      pv = json.loads(vf.read_text())
      app = pv["pod_app"]
      if app.get("sha256") is not None:                  # pinned: the bundle must be there and match
        bundle = root / fw / "podapp.pab"
        if not bundle.is_file() or rel_mod.sha256_file(bundle) != app.get("sha256") or bundle.stat().st_size != app.get("size"):
          out.append("REL:pod application bundle does not match pod_versions.json")
        elif f"{fw}/podapp.pab" not in listed:
          out.append("REL:podapp.pab is not recorded in the release file")
    except (ValueError, KeyError, AttributeError, TypeError):
      out.append("REL:pod_versions.json unreadable")
  if publish:
    if (d.get("built") or {}).get("mode") != "device":
      out.append("REL:not a device build (dry mode output is never published)")
    for key in ("pod_application", "pod_os"):
      if (d.get(key) or {}).get("status") != "pinned":
        out.append(f"REL:{key} is a placeholder")
    if not (d.get("built") or {}).get("panda_release_cert"):
      out.append("REL:panda firmware not built with the release certificate")
  for rel in all_files(root):
    if (root / rel).is_file() and not (root / rel).is_symlink() and (root / rel).stat().st_size > policy["max_blob_bytes"]:
      out.append(f"REL:{rel} exceeds the 95 MiB blob limit")
  return out


def receipt_problems(root):
  """The receipt (prebuilt.json) covers every shipped file: every file is tracked, the sidepod additions are protected, and the digest matches HEAD."""
  root = Path(root)
  if not (root / ".git").exists():
    return ["REL:no git repository: the receipt cannot be checked"]
  pm = load_module(root / "openpilot/common/prebuilt_manifest.py", "release_prebuilt_manifest")
  def git(*a):
    return subprocess.check_output(["git", "-c", "core.hooksPath=/dev/null", "-C", str(root), *a], text=True, stderr=subprocess.DEVNULL)
  out = []
  tracked = set(filter(None, git("ls-files", "-z").split("\0")))
  files = {r for r in all_files(root)}
  untracked = sorted(files - tracked)
  if untracked:
    out.append(f"REL:{len(untracked)} files are not in the receipt's inventory, first: {untracked[0]}")
  for rel in ("sidepod_release.json", "openpilot/starpilot/sidepod/release.py", "openpilot/starpilot/sidepod/firmware/pod_versions.json",
              "openpilot/starpilot/sidepod/firmware/podapp.pab", "openpilot/starpilot/sidepod/podlinkd/podlinkd"):
    if not pm.protected(rel):
      out.append(f"REL:{rel} is outside the receipt's protected inventory")
  try:
    head = git("rev-parse", "HEAD").strip()
    if not pm.valid_receipt(lambda *a: git(*a), head):
      out.append("REL:prebuilt.json does not match the committed tree")
  except subprocess.CalledProcessError:
    pass                                              # no commit yet: the builder checks again after it
  return out


def check_tree(root, policy=None, device=False, publish=False, with_receipt=False, release_tree=True):
  """All problems of a release tree. `device`: the compiled products must be there (False = dry run)."""
  policy = policy or load_policy()
  files = list(all_files(root))
  problems = check_env(root, policy, release_tree)
  problems += forbidden_path_problems(files, policy)
  problems += binary_problems(root, policy)
  problems += experimental_problems(root, policy)
  problems += product_problems(root, policy, device)
  problems += release_problems(root, policy, device, publish)
  if with_receipt:
    problems += receipt_problems(root)
  return problems


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("root")
  ap.add_argument("--device", action="store_true", help="the compiled products must be present")
  ap.add_argument("--publish", action="store_true", help="also refuse dry output and placeholder versions")
  ap.add_argument("--source", action="store_true", help="scan a SOURCE tree for the environment allow-list only")
  a = ap.parse_args(argv)
  policy = load_policy()
  problems = check_env(a.root, policy, release_tree=False) if a.source else check_tree(a.root, policy, a.device, a.publish, with_receipt=True)
  for p in problems:
    print(p)
  print("PASS" if not problems else f"FAIL: {len(problems)} problems")
  return 1 if problems else 0


if __name__ == "__main__":
  sys.exit(main())
