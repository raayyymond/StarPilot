#!/usr/bin/env python3
"""Build the PREBUILT sidepod release from a tag (package R8): source tag -> clean copy -> build -> strip development content -> firmware slot ->
`sidepod_release.json` -> `prebuilt` -> receipt -> content gate -> ONE squashed commit.  Modelled on tools/release/build_stripped.sh and build_release.sh.

Bench comma (clang, AGNOS/aarch64; never the stock checkout):

    tools/release/build_sidepod_release.sh --tag sidepod-v0.1.0 --out /data/sidepod-wt/release/out [--firmware-dir DIR] [--panda-cert FILE]

`--dry` (any machine; branch name sidepod-staging only): everything except the device-only steps: the scons compile (so no binaries and no `.so` files exist and the gate does not require
them), the mapd provider staging, the vendor/resource checks, the AGNOS / clang / panda-certificate facts.  A dry output is never publishable (the gate with
--publish refuses it) and says so in `sidepod_release.json` (`built.mode`).

It writes ONLY under --out and --work (a temporary clone, removed at the end) and runs only git (+ scons, python3, clang on a device).  It starts no
daemon, sets no Param, touches no stock file or stock checkout.  It never pushes: the last line printed is the command the owner runs after the gates.
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import sidepod_gate as gate  # noqa: E402

TAG_RE = re.compile(r"^sidepod-v\d+\.\d+\.\d+$")
BRANCH_RE = re.compile(r"^sidepod-(release|staging)$")
IDENTITY = {"GIT_COMMITTER_NAME": "Vehicle Researcher", "GIT_COMMITTER_EMAIL": "user@comma.ai",
            "GIT_AUTHOR_NAME": "Vehicle Researcher", "GIT_AUTHOR_EMAIL": "user@comma.ai"}      # tools/release/identity.sh
SKIPPED_IN_DRY = ["scons (full build, incl. the message-library .so files)", "scons panda/", "stage_mapd_provider.py", "tools/vendor/check.py",
                  "tools/resources/check.py", "AGNOS / clang / device facts"]


class BuildError(Exception):
  pass


class Run:
  """Every command the builder starts is recorded (the isolation test lists them)."""
  def __init__(self):
    self.commands = []

  def __call__(self, cmd, cwd=None, env=None, capture=False):
    self.commands.append(os.path.basename(cmd[0]))
    r = subprocess.run(cmd, cwd=cwd, env=env, check=True, text=True, stdout=subprocess.PIPE if capture else None)
    return r.stdout.strip() if capture else None


def guard_source_tree(files, policy):
  """Branch-kind guard: generated content never lives on the source branch (`sidepod`)."""
  fw = policy["firmware_dir"] + "/"
  bad = [f for f in files if f in ("sidepod_release.json", "prebuilt") or f.startswith(fw)]
  bad += [f for f in files if f in policy["message_library_products"]["shipped"]]       # our stale .so; the fork's own two .a files may stay tracked
  return bad


def copy_file(src_root, dst_root, rel):
  s, d = Path(src_root) / rel, Path(dst_root) / rel
  d.parent.mkdir(parents=True, exist_ok=True)
  if s.is_symlink():
    os.symlink(os.readlink(s), d)
  else:
    shutil.copy2(s, d)


def prune_empty_dirs(root):
  for dirpath, _, _ in os.walk(root, topdown=False):
    if dirpath != str(root) and ".git" not in Path(dirpath).parts and not os.listdir(dirpath):
      os.rmdir(dirpath)


def placeholder_versions():
  return {"_slot": "PLACEHOLDER: the pod application bundle (podapp.pab) and the pod OS manifest (podos.json) are placed here and verified by the receipt; "
                   "see tools/release/build_sidepod_release.py --firmware-dir",
          "placeholder": True, "pod_os": None, "pod_app": {"version": None, "build": None, "sha256": None, "size": None, "needs_os": None}}


def firmware_slot(out, policy, firmware_dir):
  """Fill S/firmware/: the files of --firmware-dir (R1/R6 side), or the placeholder `pod_versions.json`. Returns (pod_application, pod_os) records."""
  fw = Path(out) / policy["firmware_dir"]
  fw.mkdir(parents=True, exist_ok=True)
  if firmware_dir:
    shutil.copytree(firmware_dir, fw, dirs_exist_ok=True, symlinks=True)
    if not (fw / "pod_versions.json").is_file():
      raise BuildError(f"{firmware_dir} has no pod_versions.json")
  else:
    (fw / "pod_versions.json").write_text(json.dumps(placeholder_versions(), indent=1, sort_keys=True) + "\n")
  pv = json.loads((fw / "pod_versions.json").read_text())
  app = pv.get("pod_app") or {}
  pinned = app.get("sha256") is not None and pv.get("pod_os") is not None
  status = "pinned" if pinned else "placeholder"
  return ({"version": str(app.get("version") or "placeholder"), "build": app.get("build"), "sha256": app.get("sha256"), "status": status},
          {"version": str(pv.get("pod_os") or "placeholder"), "status": status})


def build(a):
  run = Run()
  policy = gate.load_policy()
  src, out = Path(a.source).resolve(), Path(a.out).absolute()
  work = Path(a.work).absolute() if a.work else Path(str(out) + ".src")
  if not TAG_RE.match(a.tag):
    raise BuildError(f"tag {a.tag!r} must look like sidepod-vX.Y.Z")
  a.branch = a.branch or ("sidepod-staging" if a.dry else "sidepod-release")
  if a.dry and a.branch != "sidepod-staging":
    raise BuildError("a dry build is never published: it goes to sidepod-staging only, never to the name sidepod-release")
  if not BRANCH_RE.match(a.branch):
    raise BuildError(f"branch {a.branch!r}: generated content goes to sidepod-release or sidepod-staging only, never to the source branch")
  for d in (out, work):
    if d.exists() and any(d.iterdir()):
      raise BuildError(f"{d} must be empty or absent")
  if out == src or out.is_relative_to(src) or work.is_relative_to(src) or src.is_relative_to(out):
    raise BuildError("--out / --work must be outside the source checkout")
  if not a.dry and not (Path("/AGNOS").exists() and os.uname().machine == "aarch64"):
    raise BuildError("a real build needs the bench comma (AGNOS/aarch64); use --dry elsewhere")
  commit = run(["git", "-C", str(src), "rev-parse", "--verify", "--end-of-options", f"refs/tags/{a.tag}^{{commit}}"], capture=True)
  base = a.fork_base or policy["fork_base_ref"]
  try:
    changed = run(["git", "-C", str(src), "diff", "--name-only", "-z", "--no-renames", f"{base}...{commit}"], capture=True).split("\0")
  except subprocess.CalledProcessError:
    raise BuildError(f"fork base {base!r} not found in {src}: give --fork-base")
  extra = [c for c in changed if c and not c.startswith(policy["scan_root"] + "/")]

  print(f"[-] clean clone of {a.tag} ({commit[:12]}) T={time.monotonic():.0f}")
  run(["git", "clone", "--quiet", "--shared", "--no-checkout", str(src), str(work)])
  run(["git", "-C", str(work), "-c", "advice.detachedHead=false", "checkout", "--quiet", "--detach", commit])
  try:
    files = [os.fsdecode(f) for f in gate.load_module(HERE / "release_files.py", "release_files").release_files(str(work))]
    bad = guard_source_tree(files, policy)
    if bad:
      raise BuildError(f"branch-kind guard: generated or built content is tracked in the source tag: {bad[:5]}")
    out.mkdir(parents=True, exist_ok=True)
    run(["git", "init", "--quiet", "--initial-branch", a.branch], cwd=out)
    for rel in files:
      copy_file(work, out, rel)
    if not a.dry:
      run([sys.executable, str(work / "tools/vendor/check.py")], cwd=work)
      run([sys.executable, str(work / "tools/release/stage_mapd_provider.py"), "--source", str(work), "--destination", str(out)])
      compile_tree(out, a, run)
  finally:
    if not a.keep_work:
      shutil.rmtree(work, ignore_errors=True)

  # cleanup as build_release.sh:70-78, then the development content of the policy (2.3), then the products that are never shipped
  every = list(gate.all_files(out))
  for rel in set(gate.stripped_paths(every, policy)) | {r for r in every if r.endswith(".a")} | {r for r in every if re.search(r"/models/[^/]*\.onnx", r)}:
    (out / rel).unlink()
  prune_empty_dirs(out)

  app, pod_os = firmware_slot(out, policy, a.firmware_dir)
  fw = policy["firmware_dir"]
  hashed = [r for r in policy["required_binaries"] + policy["optional_binaries"] + policy["message_library_products"]["shipped"]
            + [f"{fw}/pod_versions.json", f"{fw}/podapp.pab"] if (out / r).is_file()]
  rel_mod = gate.load_module(out / policy["scan_root"] / "release.py", "sidepod_release_switch")
  record = {"schema_version": rel_mod.SCHEMA_VERSION, "release": a.tag, "source_commit": commit,
            "build_id": a.build_id or f"{a.tag}-{commit[:12]}-{time.strftime('%Y%m%d%H%M%S')}",
            "built": device_facts(a, run), "pod_application": app, "pod_os": pod_os,
            "files": {r: rel_mod.sha256_file(out / r) for r in sorted(hashed)}}
  (out / rel_mod.RELEASE_FILE).write_text(json.dumps(record, indent=1, sort_keys=True) + "\n")
  (out / "prebuilt").touch()

  run(["git", "-c", "core.compression=0", "add", "-f", "."], cwd=out)
  gate.load_module(out / "openpilot/common/prebuilt_manifest.py", "release_prebuilt_manifest").write_receipt(out)
  run(["git", "add", "-f", "prebuilt.json"], cwd=out)
  problems = gate.check_tree(out, policy, device=not a.dry, with_receipt=True, extra=extra)
  if problems:
    raise BuildError("content gate failed, nothing committed:\n  " + "\n  ".join(problems))
  env = {**os.environ, **IDENTITY}
  msg = f"sidepod release {a.tag}\n\nsource: {commit}\nbuild: {record['build_id']}\n"
  run(["git", "-c", "core.compression=0", "-c", "gc.auto=0", "commit", "--quiet", "-m", msg], cwd=out, env=env)
  if run(["git", "rev-list", "--count", "HEAD"], cwd=out, capture=True) != "1":
    raise BuildError("the release branch is not a single commit")
  problems = gate.check_tree(out, policy, device=not a.dry, with_receipt=True, extra=extra)
  if problems:
    raise BuildError("content gate failed after the commit:\n  " + "\n  ".join(problems))
  if a.journal:
    Path(a.journal).write_text(json.dumps({"commands": sorted(set(run.commands)), "skipped": SKIPPED_IN_DRY if a.dry else [], "files": len(every)}, indent=1))
  print(f"[-] done: {out} (branch {a.branch}, one commit, {'DRY: not publishable' if a.dry else 'run the device gates C-E before pushing'})")
  if not a.dry:
    print(f"    publish after the owner's word:  git -C {out} push -f <owner fork url> {a.branch}:{a.branch}")


def compile_tree(out, a, run):
  """The device-only steps: full scons, optional release panda firmware."""
  (out / ".sconsign.dblite").unlink(missing_ok=True)
  env = {**os.environ, "SIDEPOD_RELEASE": "1", "PYTHONPATH": ":".join(str(out / p).rstrip("/") for p in ("", "msgq_repo", "opendbc_repo", "rednose_repo", "teleoprtc_repo", "tinygrad_repo", "jetlink_repo"))}
  run([a.scons, f"-j{a.jobs}"], cwd=out, env=env)
  if a.panda_cert:
    run([a.scons, "panda/"], cwd=out, env={**env, "RELEASE": "1", "CERT": str(a.panda_cert)})


def device_facts(a, run):
  if a.dry:
    return {"mode": "dry", "device": None, "agnos": None, "compiler": None, "panda_release_cert": False}
  agnos = Path("/VERSION").read_text().strip() if Path("/VERSION").is_file() else None
  return {"mode": "device", "device": os.uname().machine, "agnos": agnos, "compiler": run(["clang", "--version"], capture=True).splitlines()[0],
          "panda_release_cert": bool(a.panda_cert)}


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--tag", required=True)
  ap.add_argument("--out", required=True, help="empty or absent directory: the squashed branch content")
  ap.add_argument("--source", default=str(gate.SRC_ROOT), help="repository holding the tag (default: this one)")
  ap.add_argument("--work", help="temporary clone (default: <out>.src, removed at the end)")
  ap.add_argument("--branch", help="sidepod-release (default) or sidepod-staging (default and only choice for --dry)")
  ap.add_argument("--fork-base", help="ref of the fork the branch is measured from (default: policy fork_base_ref, origin/dev): files our branch adds or changes outside the sidepod folder are scanned too")
  ap.add_argument("--dry", action="store_true")
  ap.add_argument("--firmware-dir", help="pod application bundle + pod OS manifest to place in S/firmware/ (package R1/R6); default: the placeholder slot")
  ap.add_argument("--panda-cert", help="release certificate: panda firmware is built with RELEASE=1 CERT=...")
  ap.add_argument("--build-id")
  ap.add_argument("--jobs", type=int, default=4)
  ap.add_argument("--scons", default="scons")
  ap.add_argument("--keep-work", action="store_true")
  ap.add_argument("--journal", help="write the list of commands run and steps skipped to this file")
  a = ap.parse_args(argv)
  try:
    build(a)
  except (BuildError, subprocess.CalledProcessError) as e:
    print(f"ERROR: {e}", file=sys.stderr)
    return 1
  return 0


if __name__ == "__main__":
  sys.exit(main())
