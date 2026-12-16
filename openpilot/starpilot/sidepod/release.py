"""The release switch of the pod software and the one place where development switches are honoured.

`sidepod_release.json` (repository root) exists only in a generated release (`tools/release/build_sidepod_release.py`); `prebuilt` does NOT mean release
(`scripts/starpilot_build_flow.sh` also creates it on development builds).

* `is_release()`: the file is present, well formed, and every file it lists still has the recorded sha256.
* `dev_env()` / `dev_environ()`: the ONLY way sidepod code may read a development-only environment variable (list: tools/release/sidepod_release_policy.json,
  checked by tests/isolation/test_release_content.py).  They ignore the environment whenever the FILE IS PRESENT, valid or not: a tampered release must not
  turn into a development build.  Present-check only (no hashing), so they are cheap enough for any call site.

No imports from the rest of the tree: the release builder loads this file by path.
"""
import hashlib
import json
import os
import re
from pathlib import Path

RELEASE_FILE = "sidepod_release.json"
SCHEMA_VERSION = 1
DEFAULT_ROOT = Path(__file__).resolve().parents[3]          # <root>/openpilot/starpilot/sidepod/release.py
_COMMIT = re.compile(r"^[0-9a-f]{40}$")
_SHA256 = re.compile(r"^[0-9a-f]{64}$")


def _file(root=None) -> Path:
  return Path(root or DEFAULT_ROOT) / RELEASE_FILE


def release_file_present(root=None) -> bool:
  return os.path.lexists(_file(root))


def sha256_file(path) -> str:
  h = hashlib.sha256()
  with open(path, "rb") as f:
    for block in iter(lambda: f.read(1 << 20), b""):
      h.update(block)
  return h.hexdigest()


def structure_problems(d) -> list[str]:
  """Why `d` is not a well-formed release record (empty list: well formed). Content only; hashes are checked against files by `read_release`."""
  if not isinstance(d, dict):
    return ["not an object"]
  out = []
  if d.get("schema_version") != SCHEMA_VERSION:
    out.append("schema_version")
  if not isinstance(d.get("source_commit"), str) or not _COMMIT.match(d["source_commit"]):
    out.append("source_commit")
  if not isinstance(d.get("build_id"), str) or not d["build_id"]:
    out.append("build_id")
  if not isinstance(d.get("release"), str) or not d["release"]:
    out.append("release")
  for key in ("pod_application", "pod_os"):                 # the pinned versions: placeholders until the firmware packages exist
    v = d.get(key)
    if not isinstance(v, dict) or not isinstance(v.get("version"), str) or v.get("status") not in ("placeholder", "pinned"):
      out.append(key)
  files = d.get("files")
  if not isinstance(files, dict) or not files:
    out.append("files")
  else:
    for rel, sha in files.items():
      p = Path(rel)
      if p.is_absolute() or ".." in p.parts or not isinstance(sha, str) or not _SHA256.match(sha):
        out.append(f"files:{rel}")
  return out


def read_release(root=None):
  """The parsed record, or None unless the file is a regular file, well formed, and every listed file hashes as recorded."""
  p = _file(root)
  try:
    if p.is_symlink() or not p.is_file():
      return None
    d = json.loads(p.read_text())
  except (OSError, ValueError):
    return None
  if structure_problems(d):
    return None
  try:
    for rel, sha in d["files"].items():
      f = p.parent / rel
      if f.is_symlink() or not f.is_file() or sha256_file(f) != sha:
        return None
  except OSError:
    return None
  return d


def is_release(root=None) -> bool:
  return read_release(root) is not None


def dev_environ(root=None, env=None):
  """`os.environ` in a development tree, an empty mapping in a release."""
  return {} if release_file_present(root) else (os.environ if env is None else env)


def dev_env(name: str, default=None, root=None, env=None):
  """A development-only environment variable: its value in a development tree, `default` in a release."""
  return dev_environ(root, env).get(name, default)
