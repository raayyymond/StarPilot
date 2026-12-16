"""Host (x86_64) builds of loggerd, bootlog and podscrub, cached by the hash of their sources under ~/.cache/sidepod_iso/<hash>/.

The tracked loggerd / bootlog are aarch64 device builds and `./dev` restores them on every sync, so building in place costs about 100 s
per run (the old test). Here a build happens once per source hash; `install` copies the cached binary over the tracked one in the
host work tree (never in the git checkout).
"""
import fcntl
import hashlib
import os
import platform
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.sidepod.tests.cxx import cxx_command

OP = Path(BASEDIR) / "openpilot"
LOGGERD_SOURCES = ("system/loggerd/loggerd.cc", "system/loggerd/logger.cc", "system/loggerd/logger.h", "system/loggerd/bootlog.cc",
                   "system/loggerd/SConscript", "common/pod_isolation.h", "common/pod_isolation_gen.h", "common/params_keys.h",
                   "common/hardware/hw.h", "common/swaglog.cc", "cereal/services.py")
PODSCRUB_SOURCES = ("starpilot/sidepod/podlog/podscrub.cc", "common/pod_isolation.h", "common/pod_isolation_gen.h")
CACHE_ROOT = Path.home() / ".cache" / "sidepod_iso"


def source_hash(rels) -> str:
  h = hashlib.sha256()
  for rel in rels:
    p = OP / rel
    h.update(rel.encode() + b"\0" + (p.read_bytes() if p.exists() else b"<missing>"))
  return h.hexdigest()[:16]


def scons_env(env: dict | None = None) -> dict:
  """The environment of a scons run of this harness: `env` (default: this process's) with the Windows drives (`/mnt/<x>/...`) taken out of PATH.
  On WSL the PATH lists the Windows tool folders; every `Environment()` of the tree's SConscripts (panda/SConscript makes 18) probes PATH for compilers, each probe of a
  Windows folder crosses into the 9p file system, and one scons run took 75 s of which 2 s are the build. No tool of the host build lives there."""
  env = dict(os.environ if env is None else env)
  env["PATH"] = os.pathsep.join(p for p in env.get("PATH", "").split(os.pathsep) if not p.startswith("/mnt/"))
  return env


def _cxx():
  """the C++ compiler (c++, g++ or clang++, or $CXX): the comma 4 has clang++ only"""
  cxx = cxx_command()
  assert cxx, "no C++ compiler on PATH (c++, g++, clang++) and CXX is not set"
  return cxx


def _lock():
  CACHE_ROOT.mkdir(parents=True, exist_ok=True)
  f = open(Path(tempfile.gettempdir()) / "sidepod_iso_build.lock", "w")
  fcntl.flock(f, fcntl.LOCK_EX)
  return f


def _machine(path: Path) -> int:
  with open(path, "rb") as f:
    return int.from_bytes(f.read(20)[18:20], "little")


def loggerd_binaries(names=("loggerd", "bootlog")) -> dict[str, Path]:
  """-> {name: path of the host binary in the cache}, building (once per source hash) when the cache lacks them. The tests run the cached
  copies, never the work-tree file: another agent's `./dev` sync restores the aarch64 device binaries there at any moment."""
  want = {"x86_64": 0x3E, "aarch64": 0xB7}[platform.machine()]
  cache = CACHE_ROOT / ("loggerd-" + source_hash(LOGGERD_SOURCES))
  lock = _lock()
  try:
    if not all((cache / n).exists() for n in names):
      env = scons_env({k: v for k, v in os.environ.items() if k not in ("SCONS_CACHE", "SP_SCONS_CACHE_DIR")})
      env["PATH"] = str(Path(sys.executable).parent) + os.pathsep + env.get("PATH", "")
      env["PWD"] = BASEDIR
      for attempt in range(4):
        for n in names:
          t = OP / "system/loggerd" / n
          if t.exists() and _machine(t) != want:
            t.unlink()                                 # scons would call the restored device binary up to date
        r = subprocess.run([sys.executable, "-m", "SCons", "-j6", "--cache-disable", *(f"openpilot/system/loggerd/{n}" for n in names)],
                           cwd=BASEDIR, capture_output=True, text=True, env=env)
        assert r.returncode == 0, f"scons failed:\n{r.stdout[-3000:]}\n{r.stderr[-3000:]}"
        cache.mkdir(parents=True, exist_ok=True)
        try:
          for n in names:
            if _machine(OP / "system/loggerd" / n) != want:
              raise AssertionError(f"{n} was restored to the device build by a concurrent sync")
            shutil.copy2(OP / "system/loggerd" / n, cache / n)
          break
        except AssertionError:
          if attempt == 3:
            raise
    return {n: cache / n for n in names}
  finally:
    lock.close()


def podscrub_binary() -> Path:
  """The 30-line stdin -> stdout command around pod_isolation::scrub (design 4). Raises FileNotFoundError until P2 exists."""
  src = OP / "starpilot/sidepod/podlog/podscrub.cc"
  if not src.exists():
    raise FileNotFoundError(f"{src} does not exist")
  out = CACHE_ROOT / ("podscrub-" + source_hash(PODSCRUB_SOURCES)) / "podscrub"
  lock = _lock()
  try:
    if not out.exists():
      out.parent.mkdir(parents=True, exist_ok=True)
      r = subprocess.run([*_cxx(), "-std=c++17", "-O1", "-I", str(OP), "-I", str(OP.parent), "-o", str(out), str(src)], capture_output=True, text=True)
      assert r.returncode == 0, f"podscrub build failed:\n{r.stderr[-3000:]}"
    return out
  finally:
    lock.close()


def fakepod_binary() -> Path:
  src = OP / "starpilot/sidepod/link/tests/fakepod.cpp"
  out = CACHE_ROOT / ("fakepod-" + hashlib.sha256(src.read_bytes()).hexdigest()[:16]) / "fakepod"
  lock = _lock()
  try:
    if not out.exists():
      out.parent.mkdir(parents=True, exist_ok=True)
      r = subprocess.run([*_cxx(), "-std=c++17", "-O2", "-pthread", "-o", str(out), str(src)], capture_output=True, text=True)
      assert r.returncode == 0, f"fakepod build failed:\n{r.stderr[-3000:]}"
    return out
  finally:
    lock.close()


def podlinkd_binary() -> Path:
  """The real podlinkd, built by scons in the work tree (incremental; the same lock file as the podlinkd tests use)."""
  lock = open(Path(tempfile.gettempdir()) / "podlinkd_build.lock", "w")
  fcntl.flock(lock, fcntl.LOCK_EX)
  try:
    r = subprocess.run([sys.executable, "-m", "SCons", "-j6", "openpilot/starpilot/sidepod/podlinkd/podlinkd"], cwd=BASEDIR, capture_output=True, text=True, env=scons_env())
    assert r.returncode == 0, f"scons failed:\n{r.stdout[-3000:]}\n{r.stderr[-3000:]}"
  finally:
    lock.close()
  return OP / "starpilot/sidepod/podlinkd/podlinkd"


def cpp_canary_binary() -> Path:
  """The marked C++ pod canary (helpers/cpp_canary.cc), built here, inside the harness, against the same logging code podlinkd links
  (common/swaglog.cc, common/hardware/hw.h): never an edit of the podlinkd sources. Cached by the hash of its sources."""
  import capnproto
  import json11
  src = Path(__file__).parent / "helpers" / "cpp_canary.cc"
  rels = ("common/swaglog.cc", "common/swaglog.h", "common/hardware/hw.h", "common/pod_isolation_gen.h")
  out = CACHE_ROOT / ("cppcanary-" + hashlib.sha256(src.read_bytes() + source_hash(rels).encode()).hexdigest()[:16]) / "cpp_canary"
  lock = _lock()
  try:
    if not out.exists():
      out.parent.mkdir(parents=True, exist_ok=True)
      r = subprocess.run([*_cxx(), "-std=c++17", "-O1", "-I", str(OP), "-I", str(OP.parent), "-I", json11.INCLUDE_DIR, "-I", capnproto.INCLUDE_DIR, "-I", str(OP / "cereal/gen/cpp"), "-o", str(out), str(src),
                          str(OP / "common/swaglog.cc"), str(OP / "common/util.cc"), f"-L{json11.LIB_DIR}", "-ljson11", f"-L{capnproto.LIB_DIR}", "-lcapnp", "-lkj",
                          "-pthread", f"-Wl,-rpath,{json11.LIB_DIR}", f"-Wl,-rpath,{capnproto.LIB_DIR}"],
                         capture_output=True, text=True)
      assert r.returncode == 0, f"cpp_canary build failed:\n{r.stderr[-3000:]}"
    return out
  finally:
    lock.close()
