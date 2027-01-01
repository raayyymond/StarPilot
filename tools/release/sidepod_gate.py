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
  SWITCH:<name>             a switch of policy locked_switches is not at its required value (or cannot be read), or a new True / False constant is
                            not in that list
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
HELPERS = ("dev_env", "dev_environ", "dev_getenv")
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


def _callee(n):
  return n.id if isinstance(n, ast.Name) else n.attr if isinstance(n, ast.Attribute) else None


def _is_true_environ(n, aliases=()):
  """os.environ, a bare `environ`, getattr(os, "environ"), or a name assigned from one of them."""
  if isinstance(n, ast.Attribute):
    return n.attr == "environ" and isinstance(n.value, ast.Name) and n.value.id == "os"
  if isinstance(n, ast.Name):
    return n.id == "environ" or n.id in aliases
  return (isinstance(n, ast.Call) and _callee(n.func) == "getattr" and len(n.args) == 2 and isinstance(n.args[0], ast.Name) and n.args[0].id == "os"
          and isinstance(n.args[1], ast.Constant) and n.args[1].value == "environ")


def _has_dev_environ(expr):
  return any(isinstance(c, ast.Call) and _callee(c.func) == "dev_environ" for c in ast.walk(expr))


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
  """Every read of the process environment in one module.  kind: helper (dev_env), raw (os.environ[...] / .get / os.getenv / a mapping named env), whole (the
  environment used as a whole: copy, dict(), **, passed on), literal (a quoted name with a policy prefix).  A raw read is `gated` per READ: its receiver
  holds a `dev_environ()` result."""
  reads = []
  parents = {c: p for p in ast.walk(tree) for c in ast.iter_child_nodes(p)}
  aliases = {(al.asname or al.name) for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) and n.module == "os" for al in n.names if al.name == "environ"}
  for _ in range(2):
    for n in ast.walk(tree):
      if isinstance(n, ast.Assign) and _is_true_environ(n.value, aliases):
        aliases |= {t.id for t in n.targets if isinstance(t, ast.Name)}

  def functions(node):
    while node in parents:
      node = parents[node]
      if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
        yield node

  dev_names = {}
  for n in ast.walk(tree):
    if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
      dev_names[n] = {t.id for a in ast.walk(n) if isinstance(a, ast.Assign) and _has_dev_environ(a.value) for t in a.targets if isinstance(t, ast.Name)}

  def gated(recv, node):
    return _has_dev_environ(recv) or (isinstance(recv, ast.Name) and any(recv.id in dev_names.get(f, ()) for f in functions(node)))

  def names_of(arg):
    if isinstance(arg, ast.Constant) and isinstance(arg.value, str):
      return {arg.value}
    ident = _callee(arg) if isinstance(arg, (ast.Name, ast.Attribute)) else None
    return set(consts.get(ident, ())) if ident else set()

  def add(arg, node, kind, is_gated=False):
    names = names_of(arg)
    for n in names or {"<unresolved>"}:
      reads.append(Read(n, rel, node.lineno, kind, gated=is_gated))

  def env_like(recv):
    return _is_true_environ(recv, aliases) or (isinstance(recv, ast.Name) and recv.id in ENV_LIKE)

  for node in ast.walk(tree):
    if any(isinstance(f, ast.FunctionDef) and f.name in HELPERS for f in functions(node)):
      continue                                          # the implementation of a helper reads the environment by definition
    p = parents.get(node)
    if isinstance(node, ast.Call) and node.args:
      f = node.func
      if _callee(f) == "dev_env":
        add(node.args[0], node, "helper")
      elif isinstance(f, ast.Attribute):
        if f.attr in ("get", "pop", "setdefault") and (env_like(f.value) or _has_dev_environ(f.value)):
          add(node.args[0], node, "raw", gated(f.value, node))
        elif f.attr == "getenv" and isinstance(f.value, ast.Name) and f.value.id == "os":
          add(node.args[0], node, "raw")
      elif isinstance(f, ast.Name) and f.id == "getenv":
        add(node.args[0], node, "raw")
    elif isinstance(node, ast.Subscript) and isinstance(node.ctx, ast.Load) and (_is_true_environ(node.value, aliases) or _has_dev_environ(node.value)):
      add(node.slice, node, "raw", gated(node.value, node))
    elif isinstance(node, ast.Compare) and any(isinstance(o, (ast.In, ast.NotIn)) for o in node.ops) and any(_is_true_environ(c, aliases) for c in node.comparators):
      add(node.left, node, "raw")
    elif isinstance(node, ast.Constant) and isinstance(node.value, str) and prefix_re.match(node.value):
      reads.append(Read(node.value, rel, node.lineno, "literal"))
    if isinstance(node, (ast.Attribute, ast.Name, ast.Call)) and isinstance(getattr(node, "ctx", ast.Load()), ast.Load) and _is_true_environ(node, aliases):
      ok = ((isinstance(p, ast.Attribute) and p.attr in ("get", "pop", "setdefault") and isinstance(parents.get(p), ast.Call) and parents[p].func is p)
            or (isinstance(p, ast.Subscript) and p.value is node) or (isinstance(p, ast.Compare) and node in p.comparators)
            or (isinstance(p, (ast.Assign, ast.AnnAssign)) and p.value is node)
            or (isinstance(node, ast.Name) and isinstance(p, ast.Attribute) and p.value is node and p.attr == "environ"))
      if not ok:
        reads.append(Read("<whole>", rel, node.lineno, "whole"))
  return reads


CXX_READ = re.compile(r'(?<![\w])(dev_getenv|getenv)\s*\(\s*("[^"]*"|[\w:.]+)\s*[,)]')
PYX_READ = re.compile(r'(?:os\.)?environ\s*(?:\.get|\.pop|\.setdefault)?\s*[\(\[]\s*("[^"]*"|\'[^\']*\'|[\w.]+)|(?<![\w])getenv\s*\(\s*("[^"]*"|\'[^\']*\'|[\w.]+)')


def scan_text(rel, text, policy, prefix_re):
  """C++ getenv / dev_getenv calls, Cython environ reads, shell $NAME reads; quoted names with a policy prefix in all of them."""
  reads = []
  line = lambda m: text.count("\n", 0, m.start()) + 1       # noqa: E731
  if rel.endswith(".pyx"):
    for m in PYX_READ.finditer(text):
      arg = m.group(1) or m.group(2)
      lit = re.fullmatch(r"""["']([^"']*)["']""", arg)
      reads.append(Read(lit.group(1) if lit else "<unresolved>", rel, line(m), "raw"))
  else:
    for m in CXX_READ.finditer(text):
      lit = re.fullmatch(r'"([^"]*)"', m.group(2))
      name = lit.group(1) if lit else policy["cxx_symbols"].get(m.group(2))
      reads.append(Read(name or "<unresolved>", rel, line(m), "helper" if m.group(1) == "dev_getenv" else "cxx"))
  for m in re.finditer(r'["\']([A-Z][A-Z0-9_]*)["\']', text):
    if prefix_re.match(m.group(1)):
      reads.append(Read(m.group(1), rel, line(m), "literal"))
  for m in re.finditer(r"\$\{?([A-Z][A-Z0-9_]*)", text) if rel.endswith((".sh", "Makefile")) else []:
    if prefix_re.match(m.group(1)):
      reads.append(Read(m.group(1), rel, line(m), "shell"))
  return reads


def scan_env(root, policy, include_tests=False, files=None, extra=()):
  """All reads under the sidepod folder (`files`: only these; default every file, tests only if include_tests) and in `extra` (files outside it that our
  branch adds or changes: only reads of names the policy knows or with a policy prefix count there)."""
  prefix_re = re.compile("^(?:" + "|".join(re.escape(p) for p in policy["name_prefixes"]) + ")[A-Z0-9_]*$")
  trees, texts = {}, {}
  inside = list(files) if files is not None else list(sidepod_files(root, policy, include_tests))
  for rel in inside + [e for e in extra if e not in inside]:
    p = Path(root) / rel
    if p.is_symlink() or not p.is_file():
      continue
    name = p.name
    try:
      if name.endswith(".py") or name in ("SConscript", "SConstruct"):
        trees[rel] = ast.parse(p.read_text(), filename=rel)
      elif name.endswith(CXX_EXT + (".sh", ".pyx")) or name == "Makefile":
        texts[rel] = p.read_text(errors="replace")
    except (SyntaxError, ValueError):
      trees[rel] = ast.Module(body=[], type_ignores=[])
  consts = py_constants(trees)
  reads = []
  for rel, tree in trees.items():
    reads += scan_python(rel, tree, consts, prefix_re)
  for rel, text in texts.items():
    reads += scan_text(rel, text, policy, prefix_re)
  prefix_or_known = lambda n: n in policy["env"] or prefix_re.match(n)       # noqa: E731
  outside = set(extra) - set(inside)
  return [r for r in reads if r.rel not in outside or (r.kind != "whole" and prefix_or_known(r.name))]


def shipped_files(root, policy):
  """the files under the sidepod folder that a release keeps"""
  return [r for r in sidepod_files(root, policy, include_tests=True) if not forbidden_path_problems([r], policy)]


def check_env(root, policy, release_tree, files=None, extra=()):
  """Problems of the environment-variable allow-list.  `release_tree`: every file present is scanned (tests only where a policy entry allows them); a source
  tree is scanned without its tests, which never ship; `files` restricts the scan (see `shipped_files`); `extra`: files outside the sidepod folder that our
  branch adds or changes (derived from `git diff <fork base>` by the builder).  WHAT IT CATCHES: the direct read forms (os.environ[...] / .get / os.getenv /
  getenv / a mapping named env, an alias of os.environ, getattr(os, "environ"), the whole environment used as a value, Cython reads) in reviewed code, and every quoted
  name with a policy prefix.  It is a review aid and a regression net for honest code, not a defence against code written to hide a read."""
  problems = []
  env = policy["env"]
  for r in scan_env(root, policy, include_tests=release_tree, files=files, extra=extra):
    if r.name in policy["non_env_tokens"]:
      continue
    in_tests = "tests" in r.rel.split("/")
    if r.kind == "whole":
      if r.rel not in policy["whole_environ_allowed"] and not (in_tests and not release_tree):
        problems.append(f"ENV-WHOLE: {r.where()}")
      continue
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
    elif entry["class"] in ("test-only", "build-only"):
      if not matches(r.rel, entry.get("allowed_in", [])) and not (in_tests and not release_tree and entry["class"] == "test-only"):
        problems.append(f"ENV-{entry['class'].upper()}:{r.name} {r.where()}")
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
def elf_problem(path):
  head = Path(path).read_bytes()[:20]
  if head[:4] != b"\x7fELF":
    return "is not an ELF file"
  if head[4] != 2 or head[5] != 1 or int.from_bytes(head[18:20], "little") != 0xB7:
    return "is not an aarch64 ELF object"
  return None


def arch_problems(root, policy):
  """every compiled file the release ships must be an aarch64 ELF object"""
  out = []
  for rel in policy["required_binaries"] + policy["optional_binaries"] + policy["message_library_products"]["shipped"]:
    if (Path(root) / rel).is_file() and (why := elf_problem(Path(root) / rel)):
      out.append(f"PRODUCT:{rel} {why}")
  return out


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
  for rel in all_files(root):
    if rel.endswith(".a"):
      out.append(f"PRODUCT:{rel} is a static library")
  return out


def slot_filled(root, policy, pv):
  """does the firmware slot hold a pod bundle (pinned in `pod_versions.json`, or the bundle file is there)?  Only the placeholder does not."""
  app = pv.get("pod_app") if isinstance(pv, dict) else None
  return (isinstance(app, dict) and app.get("sha256") is not None) or (Path(root) / policy["firmware_dir"] / "podapp.pab").is_file()


def lane_model_problems(root, policy, pv):
  """the lane model the pod bundle ships must have a mounting-range row (podcal/lane_range.py), else it runs under the strictest one of the
  others without anyone having said that this is right.  `pod_versions.json` names it as lane_model.sha256 (of the model file).  A filled slot
  must carry it (a missing or misspelt key would otherwise pass unchecked); the placeholder slot has nothing to check"""
  model = pv.get("lane_model") if isinstance(pv, dict) else None
  sha = model.get("sha256") if isinstance(model, dict) else None
  if sha is None:
    return ["REL:pod_versions.json of a filled slot has no lane_model.sha256: the pod build must write it there (the sha256 of the lane model "
            "file in the bundle)"] if slot_filled(root, policy, pv) else []
  if not isinstance(sha, str) or not re.fullmatch(r"[0-9a-f]{64}", sha):
    return ["REL:pod_versions.json lane_model.sha256 is not a sha256"]
  path = Path(root) / policy["scan_root"] / "podcal/lane_range.py"
  if not path.is_file():
    return ["REL:podcal/lane_range.py missing: the lane model's mounting range cannot be checked"]
  table = load_module(path, "sidepod_lane_range")
  if not table.has_row(table.model_id_of(sha)):
    return [f"REL:lane model {sha[:8]} of pod_versions.json has no mounting-range row in podcal/lane_range.py"]
  return []


# ---------------------------------------------------------------- locked switches
def _module_level(body):
  """the statements of a module that run on import outside any function or class"""
  for n in body:
    yield n
    if isinstance(n, (ast.If, ast.Try, ast.With, ast.For, ast.While)):
      for part in (n.body, getattr(n, "orelse", []), getattr(n, "finalbody", []), *[h.body for h in getattr(n, "handlers", [])]):
        yield from _module_level(part)


def _targets(n):
  found = n.targets if isinstance(n, ast.Assign) else [n.target] if isinstance(n, (ast.AnnAssign, ast.AugAssign, ast.NamedExpr, ast.For)) else []
  return [e for t in found for e in (t.elts if isinstance(t, (ast.Tuple, ast.List)) else [t])]


def _param_default_problem(text, name, value):
  """`name` in common/params_keys.h: {"name", {flags, type, "default"}}"""
  text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
  text = re.sub(r"(?m)^\s*//.*$", "", text)
  found = re.findall(r'\{\s*"' + re.escape(name) + r'"\s*,\s*\{([^{}]*)\}', text)
  if len(found) != 1:
    return f"is declared {len(found)} times"
  parts = [x.strip() for x in found[0].split(",")]
  got = parts[2] if len(parts) > 2 else "none"
  return None if got == f'"{value}"' else f'has the default {got}, required "{value}"'


def switch_problems(root, policy):
  """Policy `locked_switches`: {file, name, value, why}.  A .py entry is a module-level constant, read with ast (nothing is imported): exactly one
  assignment, a plain literal, the listed value, and no other product code of the sidepod writes it.  A .h entry is a parameter default.  Any other
  module-level `NAME = True / False` in that product code is a problem too, so that a new switch cannot be forgotten.  A tree that holds none of the
  listed files has no switch to be on (the miniature source trees of the release tests); one listed file is enough to require all of them."""
  root, entries = Path(root), policy["locked_switches"]
  if not any((root / e["file"]).is_file() for e in entries):
    return []
  trees, out = {}, []
  for rel in sidepod_files(root, policy, include_tests=False):
    if rel.endswith(".py") and (root / rel).is_file():
      try:
        trees[rel] = ast.parse((root / rel).read_text(), filename=rel)
      except (SyntaxError, ValueError):
        out.append(f"SWITCH:? {rel} cannot be parsed")
  listed = {(e["file"], e["name"]) for e in entries}
  names = {e["name"] for e in entries if e["file"].endswith(".py")}
  for e in entries:
    rel, name, value = e["file"], e["name"], e["value"]
    if not (root / rel).is_file():
      out.append(f"SWITCH:{name} {rel} is missing")
      continue
    if rel.endswith(".h"):
      why = _param_default_problem((root / rel).read_text(errors="replace"), name, value)
      if why:
        out.append(f"SWITCH:{name} in {rel} {why}")
      continue
    if rel not in trees:
      out.append(f"SWITCH:{name} {rel} cannot be read")
      continue
    every = [n for n in ast.walk(trees[rel]) for t in _targets(n) if isinstance(t, ast.Name) and t.id == name]
    top = [n for n in _module_level(trees[rel].body) if n in every]
    if len(every) != 1 or len(top) != 1:
      out.append(f"SWITCH:{name} in {rel} is assigned {len(every)} times ({len(top)} at module level), required once at module level")
      continue
    got = getattr(top[0], "value", None)
    if not isinstance(got, ast.Constant):
      out.append(f"SWITCH:{name} in {rel} is not a plain literal")
    elif type(got.value) is not type(value) or got.value != value:
      out.append(f"SWITCH:{name} in {rel} is {got.value!r}, required {value!r}")
  for rel, tree in trees.items():
    for n in ast.walk(tree):
      for t in _targets(n):
        if isinstance(t, ast.Attribute) and t.attr in names:
          out.append(f"SWITCH:{t.attr} is also assigned in {rel}:{n.lineno}")
      if isinstance(n, ast.Call) and _callee(n.func) == "setattr" and len(n.args) > 1 and isinstance(n.args[1], ast.Constant) and n.args[1].value in names:
        out.append(f"SWITCH:{n.args[1].value} is also assigned in {rel}:{n.lineno}")
    for n in _module_level(tree.body):
      value = getattr(n, "value", None)
      values = value.elts if isinstance(value, (ast.Tuple, ast.List)) else [value]
      targets = _targets(n)
      for i, t in enumerate(targets):
        v = values[i] if len(values) == len(targets) else value
        if isinstance(t, ast.Name) and isinstance(v, ast.Constant) and isinstance(v.value, bool) and (rel, t.id) not in listed:
          out.append(f"SWITCH:{t.id} in {rel}:{n.lineno} is a True / False constant that is not in the policy's locked_switches")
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
      out += lane_model_problems(root, policy, pv)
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


def check_tree(root, policy=None, device=False, publish=False, with_receipt=False, release_tree=True, extra=()):
  """All problems of a release tree. `device`: the compiled products must be there (False = dry run)."""
  policy = policy or load_policy()
  files = list(all_files(root))
  problems = check_env(root, policy, release_tree, extra=extra)
  problems += forbidden_path_problems(files, policy)
  problems += binary_problems(root, policy)
  problems += experimental_problems(root, policy)
  problems += switch_problems(root, policy)
  problems += product_problems(root, policy, device)
  if device:
    problems += arch_problems(root, policy)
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
