"""Helpers and fixtures of the podlinkd tests (no tests in here).

Every test runs the real podlinkd binary against simulated pods (the vendored core's fakepod) over Unix sockets, on a
msgq bus isolated by OPENPILOT_PREFIX, with a temporary params root and log root.  Set PODLINKD_BIN / FAKEPOD_BIN to use
prebuilt binaries; otherwise podlinkd is built with scons in BASEDIR and fakepod with g++ from the vendored sources.
"""
# ruff: noqa: C408
import bisect
import fcntl
import itertools
import json
import os
from pathlib import Path
import shutil
import signal
import statistics
import subprocess
import sys
import tempfile
import threading
import time

import pytest

from openpilot.starpilot.sidepod.tests.cxx import cxx_command
from openpilot.cereal import log, messaging
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params

SIDEPOD = Path(BASEDIR) / "openpilot" / "starpilot" / "sidepod"
LINK_DIR = SIDEPOD / "link"
PODLINKD_DIR = SIDEPOD / "podlinkd"
SERVICES = ["podLinkState", "podFrame", "podDetections", "podLanes", "podImu", "podEncodeIdx"]
MS = 1_000_000
SEC = 1_000_000_000
POD_MARKER = {"SIDEPOD_PROC": "1"}   # podlinkd refuses to start without it (the pod supervisor sets it at exec); pass it ONLY to the daemon
GRANT_NAME = ".grant"
_counter = itertools.count()


# ---------------------------------------------------------------- binaries
def _build_lock():
  f = open(Path(tempfile.gettempdir()) / "podlinkd_build.lock", "w")
  fcntl.flock(f, fcntl.LOCK_EX)
  return f


class HostRate(threading.Thread):
  """Samples CLOCK_BOOTTIME against CLOCK_MONOTONIC_RAW every 0.25 s from creation on. The rate wanders on a WSL host (0..40 ppm seen, steps
  of 15 ppm within seconds). It is NOT part of the drift the daemon shows: the simulated pod's clock and the daemon's link clock are both built
  on RAW. It matters only where a RAW time is mapped to BOOTTIME. range() = the lowest and highest rate over any 2 s span so far, ppb."""

  def __init__(self):
    super().__init__(daemon=True)
    self.samples, self.stop_ev = [], threading.Event()
    self.start()

  def run(self):
    while not self.stop_ev.is_set():
      r0 = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
      b = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
      r1 = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
      self.samples.append((b, (r0 + r1) // 2))
      self.stop_ev.wait(0.25)

  def range(self, span=8):
    self.stop_ev.set()
    s = list(self.samples)
    rates = [((s[i + span][0] - s[i][0]) / (s[i + span][1] - s[i][1]) - 1.0) * 1e9 for i in range(len(s) - span)]
    return min(rates), max(rates)


def host_boot_minus_raw_ppb(seconds=1.5):
  """Rate of CLOCK_BOOTTIME against CLOCK_MONOTONIC_RAW on this host, ppb. Not part of the drift the daemon displays: the simulated pod's clock
  and podlinkd's link clock (design 5.1) are both CLOCK_MONOTONIC_RAW."""
  import time as _t
  b0, r0 = _t.clock_gettime_ns(_t.CLOCK_BOOTTIME), _t.clock_gettime_ns(_t.CLOCK_MONOTONIC_RAW)
  _t.sleep(seconds)
  b1, r1 = _t.clock_gettime_ns(_t.CLOCK_BOOTTIME), _t.clock_gettime_ns(_t.CLOCK_MONOTONIC_RAW)
  return ((b1 - b0) / (r1 - r0) - 1.0) * 1e9


def host_boot_minus_raw_ns():
  """CLOCK_BOOTTIME - CLOCK_MONOTONIC_RAW now, ns: from podlinkd's link clock (and the simulated pod's base clock) to the published time axis."""
  import time as _t
  r0 = _t.clock_gettime_ns(_t.CLOCK_MONOTONIC_RAW)
  b = _t.clock_gettime_ns(_t.CLOCK_BOOTTIME)
  r1 = _t.clock_gettime_ns(_t.CLOCK_MONOTONIC_RAW)
  return b - (r0 + r1) // 2


# Every test module imports these two "session" fixtures from here, and pytest keeps one fixture object per importing module, so without the cache
# below scons ran once per module and per xdist worker (8 modules x 3 workers; 5-15 s each on a clean PATH, 75 s on the WSL PATH) and fakepod was
# compiled as often.  A build is a pure function of the sources, which cannot change during a run, so once per process is the same proof;
# across the workers of one xdist run the first worker to get the build lock builds and writes a stamp named by the run's id, the others skip scons.
_BUILT = {}


@pytest.fixture(scope="session")
def podlinkd_bin():
  env = os.environ.get("PODLINKD_BIN")
  if env:
    return env
  if "podlinkd" in _BUILT:
    return _BUILT["podlinkd"]
  run_id = os.environ.get("PYTEST_XDIST_TESTRUNUID")                    # set in every xdist worker, the same for the workers of one run
  stamp = Path(tempfile.gettempdir()) / f"podlinkd_scons_done.{run_id}" if run_id else None
  lock = _build_lock()
  try:
    if stamp is None or not stamp.exists():
      target = "openpilot/starpilot/sidepod/podlinkd/podlinkd"
      r = subprocess.run([sys.executable, "-m", "SCons", "-j12", target], cwd=BASEDIR, capture_output=True, text=True)
      assert r.returncode == 0, f"scons failed:\n{r.stdout[-4000:]}\n{r.stderr[-4000:]}"
      if stamp is not None:
        stamp.write_text("built\n")                                      # only after a successful build: a failed one is tried again
  finally:
    lock.close()
  path = PODLINKD_DIR / "podlinkd"
  assert path.exists(), "scons did not produce podlinkd"
  _BUILT["podlinkd"] = str(path)
  return _BUILT["podlinkd"]


@pytest.fixture(scope="session")
def fakepod_bin(tmp_path_factory):
  env = os.environ.get("FAKEPOD_BIN")
  if env:
    return env
  if "fakepod" in _BUILT and Path(_BUILT["fakepod"]).exists():
    return _BUILT["fakepod"]
  out = tmp_path_factory.mktemp("fakepod") / "fakepod"
  cxx = cxx_command()
  assert cxx, "no C++ compiler (CXX, c++, g++, clang++)"
  r = subprocess.run([*cxx, "-std=c++17", "-O2", "-pthread", "-o", str(out), str(LINK_DIR / "tests" / "fakepod.cpp")],
                     capture_output=True, text=True)
  assert r.returncode == 0, f"fakepod build failed:\n{r.stderr[-4000:]}"
  _BUILT["fakepod"] = str(out)
  return _BUILT["fakepod"]


# ---------------------------------------------------------------- preferences
def prefs_doc(pods=None, enabled=True, mode="active", video="record", codec="h265", ml=True, imu=True, budget=120000,
              asym=0, block=False):
  """pods: {serial: "left"|"right"} or {serial: ("left", "cal.json")}."""
  out = {}
  for serial, v in (pods or {}).items():
    side, cal = (v, None) if isinstance(v, str) else v
    out[serial] = {"side": side, "calibration": cal}
  return {"version": 1, "enabled": enabled, "mode": mode, "video": video, "codec": codec, "ml": ml, "imu": imu,
          "linkBudgetKbps": budget, "blockLaneChange": block, "asymmetryNs": asym, "pods": out}


# ---------------------------------------------------------------- simulated pod
PAIR_CEILING_NS = 5000            # rawboot.hpp kCeilingNs: a (RAW, BOOTTIME) pair with a wider bracket is refused by every reader
MIN_SLOPE_SPAN_NS = 200_000_000   # rawboot.hpp kMinSlopeSpanNs


def interp_tolerance(w0, w1):
  return max(w0, w1) / 2


def extrap_tolerance(w_last, w_j, d, big_d):
  return w_last / 2 + d * (w_last + w_j) / (2 * big_d) if big_d >= MIN_SLOPE_SPAN_NS else w_last / 2


def check_pair_stats(written, skipped):
  """The fake pod's truth pairs: none written, or more than 5 % skipped (bracket above the ceiling) = the truth is not trustworthy."""
  assert written > 0, f"fake pod wrote no (RAW, BOOTTIME) pairs ({skipped} skipped above {PAIR_CEILING_NS} ns)"
  assert skipped * 20 <= written + skipped, f"fake pod skipped {skipped} of {written + skipped} (RAW, BOOTTIME) pairs (above {PAIR_CEILING_NS} ns): more than 5 %"


class Truth:
  """The simulator's clock truth: theta(t) = pod - comma = offset + drift * (t - origin) + steps, with t on the comma's
  CLOCK_MONOTONIC_RAW axis (the fake pod's clock is built on RAW, the clock the estimator runs on). The daemon publishes
  CLOCK_BOOTTIME, so pod_to_comma maps the RAW result to BOOTTIME with the dense (RAW, BOOTTIME) pairs the fake pod writes
  into the same file (a "P raw boot width" line every 20 ms, linear in between).

  Truth file format version 2 (link/tests/rawboot.hpp): header "origin offset drift v2", then "P raw boot width" and "S comma_raw delta" lines.
  `width` is the bracket (ns) of the RAW-BOOTTIME-RAW reading the pair was made from: the pair's time is only known to within it. Everything that
  compares a converted time with the truth adds `tol_*` (the width of the pairs a lookup used) to the bound it allows. A file of the old format
  (3-token header, "B" lines) is refused with an error, not misread."""

  def __init__(self, path):
    self.path = Path(path)
    self._cache = (-1, None)
    self.stats_hook = None        # SimPod sets it: () -> (written, skipped) from the fake pod's pairstats command

  def _parsed(self):
    size = self.path.stat().st_size
    if self._cache[0] != size:
      lines = self.path.read_text().splitlines()
      head = lines[0].split()
      if len(head) != 4 or head[3] != "v2":
        raise ValueError(f"truth file {self.path}: header {lines[0]!r} is not the version 2 format 'origin offset drift v2' (an old fake pod wrote it)")
      origin, offset, drift = head[:3]
      steps, raws, offs, widths = [], [], [], []
      for ln in lines[1:]:
        p = ln.split()
        if len(p) == 3 and p[0] == "S":
          steps.append((int(p[1]), int(p[2])))
        elif len(p) == 4 and p[0] == "P":
          raws.append(int(p[1]))
          offs.append(int(p[2]) - int(p[1]))
          if not 0 <= int(p[3]) <= PAIR_CEILING_NS:
            raise ValueError(f"truth file {self.path}: pair {ln!r} has a bracket width above the {PAIR_CEILING_NS} ns ceiling; refusing it")
          widths.append(int(p[3]))
        elif p and p[0] == "B":
          raise ValueError(f"truth file {self.path}: old-format pair line {ln!r} in a version 2 file")
      self._cache = (size, (int(origin), int(offset), float(drift) * 1e-6, steps, raws, offs, widths))
    return self._cache[1]

  def _load(self):
    return self._parsed()[:4]

  def raw_to_boot(self, t):
    """CLOCK_BOOTTIME reading at the CLOCK_MONOTONIC_RAW reading t (ns): linear between the pairs, the nearest pair's difference outside them."""
    raws, offs = self._parsed()[4:6]
    assert raws, "no (RAW, BOOTTIME) pairs in the truth file"
    i = bisect.bisect_left(raws, t)
    if i == 0:
      return t + offs[0]
    if i >= len(raws):   # past the last pair: continue with the slope of the last second (the host steers BOOTTIME at tens of ppm)
      j = bisect.bisect_left(raws, raws[-1] - 1_000_000_000)
      span = raws[-1] - raws[j]
      slope = (offs[-1] - offs[j]) / span if j < len(raws) - 1 and span >= MIN_SLOPE_SPAN_NS else 0.0   # a slope from pairs < 200 ms apart is noise: flat
      return t + round(offs[-1] + slope * (t - raws[-1]))
    f = (t - raws[i - 1]) / (raws[i] - raws[i - 1])
    return t + round(offs[i - 1] + f * (offs[i] - offs[i - 1]))

  def tol_raw_to_boot(self, t):
    """The uncertainty (ns) of raw_to_boot(t) from the bracket widths of the pairs the answer used (same formulas as rawboot.hpp). A pair's time is
    the midpoint of its bracket: off by at most width / 2. Between two pairs: max(w0, w1) / 2 (a convex combination). Before the first: w0 / 2.
    Past the last pair d ns, with the slope of the pair w_j that is D ns before it: w_last / 2 + d * (w_last + w_j) / (2 D); flat (w_last / 2)
    when there is no such pair or D < 200 ms."""
    raws, widths = self._parsed()[4], self._parsed()[6]
    assert raws, "no (RAW, BOOTTIME) pairs in the truth file"
    i = bisect.bisect_left(raws, t)
    if i == 0:
      return widths[0] / 2
    if i >= len(raws):
      j = bisect.bisect_left(raws, raws[-1] - 1_000_000_000)
      big_d = raws[-1] - raws[j]
      return extrap_tolerance(widths[-1], widths[j], t - raws[-1], big_d if j < len(raws) - 1 else 0)
    return interp_tolerance(widths[i - 1], widths[i])

  def check_pairs(self):
    """Fail loudly when the fake pod skipped more than 5 % of its pairs (it reports written / skipped via the pairstats command) or wrote none."""
    if self.stats_hook is not None:
      check_pair_stats(*self.stats_hook())

  def tol_pod_to_comma(self, pod):
    return self.tol_raw_to_boot(self.pod_to_raw(pod))

  def theta(self, t):
    origin, offset, drift, steps = self._load()
    return offset + drift * (t - origin) + sum(d for ts, d in steps if t >= ts)

  def pod_to_raw(self, pod):
    origin, offset, drift, steps = self._load()
    t = pod - offset
    for _ in range(4):
      t = pod - (offset + drift * (t - origin) + sum(d for ts, d in steps if t >= ts))
    return t

  def pod_to_comma(self, pod):
    return self.raw_to_boot(self.pod_to_raw(pod))


class SimPod:
  def __init__(self, bench, idx, serial, **opts):
    self.bench, self.idx, self.serial = bench, idx, serial
    self.prefix = str(bench.dir / f"pod{idx}")
    self.truth_path = bench.dir / f"truth{idx}.txt"
    self.opts = dict(opts)
    self.proc = None
    self.out = []
    self.truth = Truth(self.truth_path)
    self.truth.stats_hook = self.pair_stats

  def start(self):
    args = ["stdbuf", "-oL", self.bench.fakepod_bin, "--socket", self.prefix, "--serial", self.serial, "--truth-file", str(self.truth_path)]
    for k, v in self.opts.items():
      args += [f"--{k.replace('_', '-')}", str(v)]
    self.proc = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    threading.Thread(target=self._read, daemon=True).start()
    self.wait_out("READY")

  def _read(self):
    for ln in self.proc.stdout:
      self.out.append(ln.strip())

  def pair_stats(self):
    """(written, skipped) of the fake pod's (RAW, BOOTTIME) pairs, from its pairstats command."""
    n = len(self.out)
    self.cmd("pairstats")
    line = next(ln for ln in self.out[n:] if ln.startswith("PAIRSTATS"))
    kv = dict(x.split("=") for x in line.split()[1:])
    return int(kv["written"]), int(kv["skipped"])

  def wait_out(self, word, timeout=10.0, start=0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
      if any(word in ln for ln in self.out[start:]):
        return True
      time.sleep(0.02)
    raise AssertionError(f"pod {self.serial}: no '{word}' in {self.out[-10:]}")

  def cmd(self, line, wait=True):
    n = len(self.out)
    self.proc.stdin.write(line + "\n")
    self.proc.stdin.flush()
    if wait:
      self.wait_out("ok", start=n)

  def stop(self):
    if self.proc and self.proc.poll() is None:
      try:
        self.proc.stdin.write("quit\n")
        self.proc.stdin.flush()
      except (BrokenPipeError, ValueError):
        pass
      try:
        self.proc.wait(3)
      except subprocess.TimeoutExpired:
        self.proc.kill()
        self.proc.wait()


class Collector(threading.Thread):
  """Drains the six services into memory (raw bytes with the receive time); parsing happens on demand."""

  def __init__(self):
    super().__init__(daemon=True)
    self.socks = {}
    self.raw = {s: [] for s in SERVICES}
    self.lock = threading.Lock()
    self.stop_ev = threading.Event()
    self.start()

  def run(self):
    while not self.stop_ev.is_set():
      got = False
      for s in SERVICES:       # a service exists once the daemon has created its publisher
        if s not in self.socks:
          try:
            self.socks[s] = messaging.sub_sock(s)
          except Exception:  # noqa: BLE001
            pass
      for s, sock in list(self.socks.items()):
        msgs = messaging.drain_sock_raw(sock)
        if msgs:
          got = True
          now = time.monotonic_ns()
          with self.lock:
            self.raw[s].extend((now, m) for m in msgs)
      if not got:
        time.sleep(0.004)

  def count(self, s):
    with self.lock:
      return len(self.raw[s])

  def events(self, s, start=0):
    with self.lock:
      items = self.raw[s][start:]
    return [(t, messaging.log_from_bytes(m)) for t, m in items]

  def last(self, s):
    with self.lock:
      if not self.raw[s]:
        return None
      return messaging.log_from_bytes(self.raw[s][-1][1])

  def close(self):
    self.stop_ev.set()
    self.join(2)


class GrantKeeper(threading.Thread):
  """Stands in for podlogd: touches `<log root>/.grant` every 0.5 s while it is on. Default in every Bench: ON (the supervisor always runs
  podlogd beside podlinkd, so a fresh grant is the normal state); the grant tests pause / resume / remove it. podlinkd writes video only
  while the file is younger than 10 s."""

  def __init__(self, root):
    super().__init__(daemon=True)
    self.path = Path(root) / GRANT_NAME
    self.on = threading.Event()
    self.stop_ev = threading.Event()
    self.resume()
    self.start()

  def touch(self):
    with open(self.path, "a"):
      pass
    os.utime(self.path)

  def resume(self):
    self.touch()
    self.on.set()

  def pause(self, age_s=None):
    """No more refreshes; age_s sets the file's age now (default: leave it)."""
    self.on.clear()
    if age_s is not None:
      t = time.time() - age_s
      os.utime(self.path, (t, t))

  def remove(self):
    self.on.clear()
    try:
      self.path.unlink()
    except FileNotFoundError:
      pass

  def run(self):
    while not self.stop_ev.wait(0.5):
      if self.on.is_set():
        try:
          self.touch()
        except OSError:
          pass


class Daemon:
  def __init__(self, bench):
    self.bench = bench
    self.proc = None
    self.log = None

  def start(self, extra=()):
    b = self.bench
    prefixes = ",".join(f"unix:{p.prefix}" for p in b.pods)
    args = [b.podlinkd_bin, "--transport", prefixes, "--log-root", str(b.logroot), "--calibration-dir", str(b.dir / "cal"), *extra, *b.daemon_args]
    self.log = open(b.dir / "daemon.log", "ab")
    self.stopped_by_us = False
    self.proc = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT, env=dict(os.environ, **b.daemon_env))

  def status_text(self):
    """what became of the daemon process: still running, exit status, or the signal that killed it"""
    if self.proc is None:
      return "never started"
    rc = self.proc.poll()
    if rc is None:
      return f"still running (pid {self.proc.pid})"
    if rc < 0:
      try:
        name = signal.Signals(-rc).name
      except ValueError:
        name = "?"
      return f"killed by signal {name} ({-rc}), pid {self.proc.pid}" + (" (sent by the test)" if getattr(self, "stopped_by_us", False) else "")
    return f"exit status {rc}, pid {self.proc.pid}"

  def died_unexpectedly(self):
    return self.proc is not None and self.proc.poll() is not None and not getattr(self, "stopped_by_us", False)

  def stop(self, sig=signal.SIGTERM, timeout=10):
    if self.proc and self.proc.poll() is None:
      self.stopped_by_us = True
      self.proc.send_signal(sig)
      try:
        self.proc.wait(timeout)
      except subprocess.TimeoutExpired:
        self.proc.kill()
        self.proc.wait()
    if self.log:
      self.log.close()
      self.log = None

  def alive(self):
    return self.proc is not None and self.proc.poll() is None

  def rss_kb(self):
    for ln in Path(f"/proc/{self.proc.pid}/status").read_text().splitlines():
      if ln.startswith("RssAnon:"):          # private heap and stacks; the msgq shared-memory queues fill on first use and are not growth
        return int(ln.split()[1])
    return 0

  def cpu_seconds(self):
    parts = Path(f"/proc/{self.proc.pid}/stat").read_text().rsplit(")", 1)[1].split()
    return (int(parts[11]) + int(parts[12])) / os.sysconf("SC_CLK_TCK")


class Bench:
  def __init__(self, podlinkd_bin, fakepod_bin):
    self.podlinkd_bin, self.fakepod_bin = podlinkd_bin, fakepod_bin
    self.dir = Path(tempfile.mkdtemp(prefix="plb", dir="/tmp"))
    self.logroot = self.dir / "logs"
    self.logroot.mkdir()
    (self.dir / "cal").mkdir()
    self.prefix = f"plb{os.getpid()}x{next(_counter)}"
    self._env = {k: os.environ.get(k) for k in ("OPENPILOT_PREFIX", "PARAMS_ROOT", "LOG_ROOT")}
    os.environ["OPENPILOT_PREFIX"] = self.prefix
    os.environ["PARAMS_ROOT"] = str(self.dir / "params")
    os.environ["LOG_ROOT"] = str(self.logroot)
    self.shm = Path("/dev/shm") / f"msgq_{self.prefix}"
    self.shm.mkdir(exist_ok=True)
    self.params = Params()
    self.pods = []
    self.daemon = Daemon(self)
    self.daemon_args = []
    self.daemon_env = dict(POD_MARKER)          # the marker tests clear it
    self.grant = GrantKeeper(self.logroot)
    self.collector = Collector()

  # -- setup
  def add_pod(self, serial, **opts):
    pod = SimPod(self, len(self.pods), serial, **opts)
    self.pods.append(pod)
    pod.start()
    return pod

  def set_prefs(self, doc):
    self.params.put("SidePodPreferences", doc, block=True)

  def set_prefs_raw(self, text):
    Path(self.params.get_param_path("SidePodPreferences")).write_text(text)

  def set_onroad(self, onroad, route=None):
    self.params.put_bool("IsOffroad", not onroad, block=True)
    if route is not None:
      self.params.put("CurrentRoute", route, block=True)

  def start(self, extra=()):
    self.daemon.start(extra)

  # -- reading
  def state(self):
    e = self.collector.last("podLinkState")
    return e.podLinkState if e is not None else None

  def pod_state(self, serial):
    st = self.state()
    if st is None:
      return None
    for p in st.pods:
      if p.serial == serial:
        return p
    return None

  def wait_for(self, fn, timeout=15.0, msg="condition", interval=0.05):
    t0 = time.monotonic()
    last = None
    while time.monotonic() - t0 < timeout:
      try:
        last = fn()
      except Exception as ex:  # noqa: BLE001  (a message that is not there yet)
        last = ex
        time.sleep(interval)
        continue
      if last:
        return last
      time.sleep(interval)
    raise AssertionError(f"timed out after {timeout}s waiting for {msg} (last: {last!r})")

  def wait_locked(self, serial, timeout=20.0):
    return self.wait_for(lambda: self.pod_state(serial) and self.pod_state(serial).sync.state == "locked", timeout, f"{serial} locked")

  def wait_active(self, serial, timeout=20.0):
    return self.wait_for(lambda: self.pod_state(serial) and self.pod_state(serial).state == "active", timeout, f"{serial} active")

  def settle(self, seconds):
    time.sleep(seconds)

  def keep_evidence(self, why):
    """copy the daemon's log and what became of the process (exit status / signal) into a kept folder that outlives the bench:
    $SIDEPOD_TEST_KEEP, else /tmp/podlinkd_kept.  Returns the folder."""
    root = Path(os.environ.get("SIDEPOD_TEST_KEEP") or "/tmp/podlinkd_kept")
    dest = root / self.dir.name
    dest.mkdir(parents=True, exist_ok=True)
    log = self.dir / "daemon.log"
    if log.exists():
      shutil.copy2(log, dest / "daemon.log")
    (dest / "status.txt").write_text(f"reason: {why}\ndaemon: {self.daemon.status_text()}\n")
    return dest

  def close(self):
    self.grant.stop_ev.set()
    if self.daemon.died_unexpectedly():
      import sys
      print(f"podlinkd bench: the daemon died on its own ({self.daemon.status_text()}); evidence kept in {self.keep_evidence('daemon found dead at close')}", file=sys.stderr)
    self.daemon.stop()
    for p in self.pods:
      p.stop()
    self.collector.close()
    for k, v in self._env.items():
      if v is None:
        os.environ.pop(k, None)
      else:
        os.environ[k] = v
    shutil.rmtree(self.dir, ignore_errors=True)
    shutil.rmtree(self.shm, ignore_errors=True)


@pytest.fixture
def make_bench(podlinkd_bin, fakepod_bin, request):
  made = []
  request.node._podlinkd_benches = made          # read by pytest_runtest_makereport below (a failing test keeps its evidence)

  def factory():
    b = Bench(podlinkd_bin, fakepod_bin)
    made.append(b)
    return b

  yield factory
  for b in made:
    b.close()


# ---------------------------------------------------------------- checks shared by several test files
def conversion_errors(bench, truth, serial_slot, service="podFrame", fields=("sof",), start=0):
  """For every message of one pod with timesConverted: (field, error_ns, allowed_ns) against the simulator's truth. allowed_ns = the
  message's published bound plus the truth's own uncertainty at that instant (the bracket widths of its (RAW, BOOTTIME) pairs)."""
  truth.check_pairs()
  res = []
  for _, e in bench.collector.events(service, start):
    m = getattr(e, service)
    if m.pod != serial_slot or not m.timesConverted:
      continue
    for f in fields:
      raw = getattr(m, f"{f}PodNs")
      conv = getattr(m, f"{f}Ns")
      res.append((f, conv - truth.pod_to_comma(raw), m.syncBoundNs + truth.tol_pod_to_comma(raw)))
  return res


def check_drift(bench, serial, injected_ppb, tol_ppb):
  """The pod clock's drift from the raw bins podlinkd publishes for a refit, against the injected one. Returns (measured_ppb, displayed_ppb).

  measured = the median slope over all pairs of two-sided bins at least 1 s apart, taken through the middle of the down and the up winner: a delay
  common to both directions cancels, and a few bins held up by a busy machine do not move a median.
  sync.driftPpb itself is a DISPLAY figure without an accuracy claim (link/sync.hpp), so over a window of a few seconds it is not compared with the
  injected drift: it is a plain least-squares fit through the winner of every 0.5 s bin, and one bin at either end of the window that holds only a few,
  held-up samples (the link came up late in it, or it is still open) tilts it: 1.7 ms late in the first bin of 9 s = 27 ppm. No conversion uses it.
  podlinkd/tests/test_drift_display.cpp pins that down on virtual clocks; the forward-step test compares the figure after a full 60 s window."""
  mid, shown = [], None
  for _, e in bench.collector.events("podLinkState"):
    for p in e.podLinkState.pods:
      if p.serial == serial:
        shown = p.sync.driftPpb
        mid += [((b.downT1Ns + b.upRxNs) / 2, (b.downMinNs + b.upMaxNs) / 2) for b in p.sync.bins if b.hasDown and b.hasUp]
  assert len(mid) >= 10 and mid[-1][0] - mid[0][0] >= 5 * SEC, (serial, len(mid))
  measured = statistics.median((y1 - y0) / (t1 - t0) for (t0, y0), (t1, y1) in itertools.combinations(mid, 2) if t1 - t0 >= SEC) * 1e9
  assert abs(measured - injected_ppb) < tol_ppb, (serial, measured, injected_ppb)
  return measured, shown


TF_CLOCK_MODEL_VIOLATED = 1 << 8


def step_timeline(bench, pod, step_ns, n0, horizon_s=80.0):
  """Step the pod clock by step_ns and follow the podFrame stream until it is converted again (or horizon_s). Returns
  (t_detect, t_resume, evs): t_detect = seconds from the step command to the first unconverted podFrame, t_resume = seconds
  to the first converted podFrame after that (None if it did not resume within the horizon); evs = [(t_s, podFrame)] from n0,
  t_s relative to the step command (collector receive times)."""
  t_cmd = time.monotonic_ns()
  pod.cmd(f"step {step_ns}")
  t_detect = t_resume = None
  evs = []
  while time.monotonic_ns() - t_cmd < horizon_s * 1e9:
    time.sleep(0.5)
    evs = [((t - t_cmd) / 1e9, e.podFrame) for t, e in bench.collector.events("podFrame", n0)]
    t_detect = next((t for t, m in evs if t > 0 and not m.timesConverted), None)
    if t_detect is not None:
      t_resume = next((t for t, m in evs if t > t_detect and m.timesConverted), None)
      if t_resume is not None:
        break
  return t_detect, t_resume, evs


def held_messages(evs):
  """The podFrames of step_timeline's evs from the first unconverted one after the step command up to (not including) the first converted one
  after it, chosen by POSITION in the stream, not by receive time: the collector stamps every message of one drained batch with the same time,
  so on a loaded machine a pre-step frame, correctly converted, drained in the same batch as the first unconverted one has time == t_detect and a
  selection `t_detect <= t < t_resume` counts it as "held" (seen 2 in about 50 loaded runs, never a wrong conversion)."""
  i = next((k for k, (t, m) in enumerate(evs) if t > 0 and not m.timesConverted), None)
  if i is None:
    return []
  j = next((k for k in range(i + 1, len(evs)) if evs[k][1].timesConverted), len(evs))
  return [m for _, m in evs[i:j]]


def audit_video_units(bench, truth, serial_slot=0, start_idx=0, start_frame=0):
  """Per podEncodeIdx entry of one pod: how its times relate to the truth and to its FRAME_META. Returns a list of dicts:
  cam, frame, converted, mid_valid, flags, bound, sync_state, hold_ms (pubNs - rxNs), meta_late_ms (the unit's FRAME_META receive
  time minus the unit's own, None if no PodFrame of that frame was seen), err_ns (worst |converted - true| over sof/enc/tx),
  mid_err_ns (|published mid - true mid|, None unless mid_valid; the true mid is the truth conversion of the PodFrame's pod-time
  mid-exposure offset from sof). `wrong` = a time outside its published bound while the unit says it is converted / valid."""
  truth.check_pairs()
  metas = {}
  for _, e in bench.collector.events("podFrame", start_frame):
    m = e.podFrame
    if m.pod == serial_slot:
      metas[(m.cam, m.frameId)] = m
  rows = []
  for _, e in bench.collector.events("podEncodeIdx", start_idx):
    x = e.podEncodeIdx
    if x.pod != serial_slot:
      continue
    r = dict(cam=x.cam, frame=x.frameId, converted=x.timesConverted, mid_valid=x.midExposureValid, flags=x.timeFlags,
             bound=x.syncBoundNs, sync_state=str(x.syncState), hold_ms=(x.pubNs - x.rxNs) / 1e6, meta_late_ms=None,
             err_ns=None, mid_err_ns=None, wrong=False)
    fm = metas.get((x.cam, x.frameId))
    if fm is not None and x.rxNs < 2**63:
      r["meta_late_ms"] = (fm.rxNs - x.rxNs) / 1e6
    if x.timesConverted:
      errs = [abs(getattr(x, f"{f}Ns") - truth.pod_to_comma(getattr(x, f"{f}PodNs"))) for f in ("sof", "enc", "tx")]
      tol = max(truth.tol_pod_to_comma(getattr(x, f"{f}PodNs")) for f in ("sof", "enc", "tx"))   # the truth's own width (see Truth)
      r["err_ns"] = max(errs)
      r["wrong"] = r["err_ns"] > x.syncBoundNs + tol
      if x.midExposureValid and fm is not None and fm.timesConverted and fm.midExposureValid:
        k = fm.midExposureNs - fm.sofNs                       # the pod-time offset of the mid-exposure from sof (same stamp set, same clock)
        r["mid_err_ns"] = abs(x.midExposureNs - truth.pod_to_comma(x.sofPodNs + k))
        r["wrong"] = r["wrong"] or r["mid_err_ns"] > 2 * x.syncBoundNs + 2 * truth.tol_pod_to_comma(x.sofPodNs + k)   # the reference k is itself converted: two bounds
    rows.append(r)
  return rows


def seg_dir(logroot, route, n):
  d = Path(logroot) / f"{route}--{n}"
  d.mkdir(parents=True, exist_ok=True)
  return d


def check_files_decodable(bench, file_of):
  """The recording checker shared by the recording tests: every written unit of the index lies inside its file, the units of one file are
  contiguous from offset 0 to the end of the file (no truncated unit, no unit missing between two others), and the file's first unit and
  every unit that follows a gap in the pod's access-unit sequence start with an Annex-B start code and are a keyframe carrying parameter
  sets (flags bit 0 and 1), so a decoder resumes there. file_of(x) -> Path of the file a PodEncodeIdx record belongs to. Returns the number
  of restarts after a gap."""
  per = {}
  for _, e in bench.collector.events("podEncodeIdx"):
    x = e.podEncodeIdx
    if x.written:
      per.setdefault(file_of(x), []).append(x)
  restarts = 0
  for f, units in per.items():
    data = f.read_bytes()
    units.sort(key=lambda u: u.fileOffset)
    pos, prev = 0, None
    for u in units:
      assert u.fileOffset == pos, (f, u.fileOffset, pos)
      assert u.fileOffset + u.length <= len(data)
      head = data[u.fileOffset:u.fileOffset + 4]
      assert head == b"\x00\x00\x00\x01" or head[:3] == b"\x00\x00\x01", (f, u.fileOffset)
      if prev is None or u.auSeq != prev + 1:
        assert (u.flags & 3) == 3, (f, u.fileOffset, u.auSeq, u.flags)      # a restart is a keyframe with parameter sets
        restarts += 1 if prev is not None else 0
      pos, prev = u.fileOffset + u.length, u.auSeq
    assert pos == len(data), (f, pos, len(data))
  return restarts
