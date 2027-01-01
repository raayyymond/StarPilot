"""The merge proof script itself (tools/sidepod_merge_proof.sh), run for real in a throw-away repository whose steps are stubs: each test takes seconds.

The copy of the script differs from the committed one in four places only (`proof_repo` asserts them): no wait for quiet CPUs and no sampling time, the CPU
counters come from a program of the test, and the world locks are files of the test."""
import json
import os
import pickle
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

from openpilot.common.basedir import BASEDIR

T = "openpilot/starpilot/sidepod/tests"
U = "openpilot/starpilot/ui/tests"
UI_FILES = [f"{U}/test_{n}.py" for n in ("pod_gateway", "pod_gateway_faults", "sidepod_settings", "onroad_pod_calibration", "pod_identity", "pod_identity_base_tree")]
HUD = "openpilot/starpilot/system/starport/tests/test_birds_eye_hud_pods.py"
WORLD_FILES = [f"{T}/test_world_a.py", f"{T}/test_world_b.py"]
OTHER_FILES = [f"{T}/test_alpha.py", f"{T}/sub/test_deeper.py", f"{T}/beta_test.py", *UI_FILES, HUD]

# Stands for BOTH the namespace wrapper and ./dev. It notes the test files it is given and writes a result file with one test per file; what else it does is
# read from <repo>/../control (the script clears the environment).
STUB = r'''#!/bin/bash
CTL="$(dirname "$(readlink -f "$0")")/../../control"
[ -d "$CTL" ] || CTL="$(dirname "$(readlink -f "$0")")/../control"
if [ -f "$CTL/hang" ]; then
  grep SigIgn /proc/self/status > "$CTL/sigign"
  sleep 300 & echo "$$ $!" > "$CTL/pids"; wait
fi
python3 -I "$CTL/fake.py" "$CTL" "$@"
'''

FAKE = r'''import pickle, re, sys
from pathlib import Path
ctl, line = Path(sys.argv[1]), " ".join(sys.argv[2:])
xml = re.search(r"--junitxml=(\S+?\.xml)", line)
if xml:
  xml = Path(xml.group(1))
  files = [a for a in line.split() if a.endswith(".py")]
  (ctl / f"{xml.stem}.files").write_text("\n".join(files))
  if "--basetemp=" in line:
    files = ["test_world.py"]
    base = Path(re.search(r"--basetemp=([^\s']+)", line).group(1))
    for name, count in __import__("json").loads((ctl / "records.json").read_text()).items():
      world = base / f"world_{name}"
      world.mkdir(parents=True)
      with open(world / "result.pickle", "wb") as f:
        pickle.dump({"result": {"pod_log_text": b"x BOOTH-P1-R1 " * count}}, f)
  cases = "".join(f'<testcase classname="{f[:-3].replace("/", ".")}" name="t"/>' for f in files)
  xml.write_text(f"<testsuites><testsuite>{cases}</testsuite></testsuites>")
print("built")
print("1 passed")
'''

GIT = ("git", "-c", "user.name=t", "-c", "user.email=t@t")


def write(path: Path, text: str, mode: int = 0o644):
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(text)
  path.chmod(mode)


STATCMD = """n=$(($(cat {tmp}/ticks) + 1)); echo $n > {tmp}/ticks
echo "cpu  0 0 0 0 0 0 0 0 0 0"
i=0; for s in $(cat {tmp}/busy); do echo "cpu$i $((n * s)) 0 0 $((n * (100 - s))) 0 0 0 0 0 0"; i=$((i + 1)); done
"""


class ProofRepo:
  def __init__(self, tmp: Path):
    self.repo, self.ctl, self.proofs = tmp / "repo", tmp / "control", tmp / "proofs"
    (tmp / "statcmd").write_text(STATCMD.format(tmp=tmp))
    self.busy_file, self.ticks = tmp / "busy", tmp / "ticks"
    self.ticks.write_text("0\n")
    self.busy({})
    src = Path(BASEDIR)
    text = (src / "tools/sidepod_merge_proof.sh").read_text()
    for old, new in (("seq 1 36", "seq 1 0"), ("/tmp/sidepod_", f"{tmp}/lock_"), ("cat /proc/stat", f"bash {tmp}/statcmd"), ("SAMPLE_S=5;", "SAMPLE_S=0;")):
      assert old in text, f"the script no longer holds {old!r}: adapt this test"
      text = text.replace(old, new)
    write(self.repo / "tools/sidepod_merge_proof.sh", text, 0o755)
    for name in ("sidepod_proof_count.py", "sidepod_proof_worldcheck.py"):
      if (src / "tools" / name).exists():
        write(self.repo / "tools" / name, (src / "tools" / name).read_text())
    for name in ("worldpool.py", "tokens.py"):
      write(self.repo / T / "isolation" / name, (src / T / "isolation" / name).read_text())
    for name in ("tools/sidepod_test_ns.sh", "dev"):
      write(self.repo / name, STUB, 0o755)
    for name in [*WORLD_FILES, *OTHER_FILES, f"{T}/test_podlinkd_x.py", f"{T}/isolation/test_world.py", f"{T}/helper.py"]:
      write(self.repo / name, "")
    write(self.repo / "openpilot/starpilot/sidepod/podlog/podlogd.py",      # a floor no disk is below
          "STOCK_ALERT_PERCENT = 7\nMIN_FREE_BYTES = 0\ndef yield_floor(total):\n  return -(10 * 2**30)\n")
    write(self.repo / "tools/sidepod_proof_baseline.json",
          json.dumps({"full": {"min_tests": len(WORLD_FILES) + len(OTHER_FILES), "files": []}, "world1": {"min_tests": 1, "files": []}}))
    write(self.ctl / "fake.py", FAKE)
    write(self.repo / ".gitignore", "__pycache__/\n")
    subprocess.run([*GIT, "init", "-q"], cwd=self.repo, check=True)
    subprocess.run([*GIT, "add", "."], cwd=self.repo, check=True)
    subprocess.run([*GIT, "commit", "-q", "-m", "x"], cwd=self.repo, check=True)
    self.head = subprocess.run(["git", "rev-parse", "--short=10", "HEAD"], cwd=self.repo, check=True, capture_output=True, text=True).stdout.strip()
    self.out = self.proofs / f"proof_{self.head}.txt"

  def start(self, steps: str) -> subprocess.Popen:
    env = {**os.environ, "PROOF_DIR": str(self.proofs), "PROOF_STEPS": steps}
    env.pop("MPROOF_CLEAN", None)
    return subprocess.Popen(["bash", str(self.repo / "tools/sidepod_merge_proof.sh")], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))     # a shell cannot trap a signal that it inherits as ignored

  def run(self, steps: str) -> tuple[int, str]:
    p = self.start(steps)
    printed, _ = p.communicate(timeout=60)
    return p.returncode, self.out.read_text() if self.out.exists() else printed

  def busy(self, shares: dict, other: int = 0):
    """Per cent busy of each CPU of the made-up /proc/stat: `shares` by CPU number, every other CPU `other`."""
    n = max(max(os.sched_getaffinity(0)) + 1, os.cpu_count())
    self.busy_file.write_text(" ".join(str(shares.get(c, other)) for c in range(n)) + "\n")

  def files(self, part: str) -> list[str]:
    return (self.ctl / f"{part}.files").read_text().split()


@pytest.fixture
def proof_repo(tmp_path):
  return ProofRepo(tmp_path)


def test_full_runs_in_two_parts_that_together_are_the_one_list_of_test_files(proof_repo):
  code, out = proof_repo.run("full")
  assert code == 0 and out.rstrip().endswith(f"PROOF PARTIAL {proof_repo.head} full"), out
  first, second = proof_repo.files("full1"), proof_repo.files("full2")
  assert sorted(first) == sorted(WORLD_FILES)
  assert sorted(second) == sorted(OTHER_FILES)      # no test_podlinkd file, nothing of isolation/, no file twice
  assert f"[set: {len(first) + len(second)} files, {len(first) + len(second)} tests]" in out and "SET SHRUNK" not in out, out


@pytest.mark.parametrize("records,ok", [({"pods": 3, "branch": 2, "nofilter": 1, "grey": 1}, True),
                                        ({"pods": 3, "branch": 0, "nofilter": 1, "grey": 1}, False), ({"pods": 3, "nofilter": 1, "grey": 1}, False),
                                        ({"pods": 3, "branch": 2, "nofilter": 1}, False)])
def test_a_world_step_fails_when_a_world_with_pods_has_no_factory_record_in_its_pod_log(proof_repo, records, ok):
  (proof_repo.ctl / "records.json").write_text(json.dumps(records))
  code, out = proof_repo.run("world1")
  assert "pod log check: pods: factory record x3;" in out, out
  if ok:
    assert code == 0 and out.rstrip().endswith(f"PROOF PARTIAL {proof_repo.head} world1"), out
  else:
    assert code == 1 and out.rstrip().endswith(f"PROOF FAIL {proof_repo.head} world1"), out
    if "grey" not in records:
      assert "grey: no result" in out, out
    else:
      assert ("branch: factory record x0 -> FAILED" in out) if "branch" in records else ("branch: no result" in out), out


def test_a_start_refused_for_a_dirty_tree_leaves_no_older_pass(proof_repo):
  proof_repo.proofs.mkdir()
  proof_repo.out.write_text(f"PROOF PASS {proof_repo.head}\n")
  (proof_repo.repo / "stray.txt").write_text("x\n")
  p = proof_repo.start("build")
  p.communicate(timeout=60)
  assert p.returncode == 3
  assert proof_repo.out.read_text() == f"PROOF REFUSED {proof_repo.head} dirty\n"


def alive(pid: int) -> bool:
  try:
    return Path(f"/proc/{pid}/stat").read_text().rpartition(")")[2].split()[0] not in "ZX"
  except OSError:
    return False


@pytest.mark.parametrize("step,sig,status", [("build", signal.SIGTERM, 143), ("rf", signal.SIGINT, 130), ("drybuild", signal.SIGTERM, 143)])
def test_term_or_int_during_a_step_kills_its_processes_and_the_result_says_interrupted(proof_repo, step, sig, status):
  (proof_repo.ctl / "hang").write_text("")
  p = proof_repo.start(step)
  pids_file, pids = proof_repo.ctl / "pids", []
  try:
    deadline = time.monotonic() + 30
    while not (pids_file.exists() and len(pids_file.read_text().split()) == 2):
      assert p.poll() is None and time.monotonic() < deadline, "the stub step did not start"
      time.sleep(0.05)
    pids = [int(x) for x in pids_file.read_text().split()]
    assert not int((proof_repo.ctl / "sigign").read_text().split()[1], 16) & (1 << (signal.SIGINT - 1)), "the step inherits SIGINT as ignored"
    p.send_signal(sig)
    p.communicate(timeout=30)
    deadline = time.monotonic() + 10
    while any(alive(x) for x in pids) and time.monotonic() < deadline:
      time.sleep(0.05)
    assert not [x for x in pids if alive(x)], "processes of the step survived"
  finally:
    for x in pids:
      if alive(x):
        os.kill(x, signal.SIGKILL)
    if p.poll() is None:
      p.kill()
      p.wait()
  assert p.returncode == status
  assert proof_repo.out.read_text().rstrip().endswith(f"PROOF FAIL {proof_repo.head} interrupted")
  assert not (proof_repo.proofs / f"work_{proof_repo.head}" / "disktmp").exists()


def test_busy_cpus_of_its_own_stop_the_proof_before_any_step(proof_repo, monkeypatch):
  monkeypatch.delenv("PROOF_ALLOW_LOADED", raising=False)
  proof_repo.busy({c: 90 for c in os.sched_getaffinity(0)})
  code, out = proof_repo.run("world1")
  assert code == 5 and out.rstrip().endswith(f"PROOF REFUSED {proof_repo.head} load"), out
  assert "busy 90.0 %" in out and "PROOF_ALLOW_LOADED=1" in out and "world1  " not in out, out
  assert not list(proof_repo.proofs.glob("work_*"))


def test_load_on_other_cpus_does_not_stop_the_proof(proof_repo, monkeypatch):
  monkeypatch.delenv("PROOF_ALLOW_LOADED", raising=False)
  mine = sorted(os.sched_getaffinity(0))
  assert len(mine) >= 2, "this test needs two CPUs"
  proof_repo.busy({mine[0]: 3}, other=100)                                 # every CPU but one fully busy, and the proof pinned to that one
  (proof_repo.ctl / "records.json").write_text(json.dumps({"pods": 3, "branch": 2, "nofilter": 1, "grey": 1}))
  before = os.sched_getaffinity(0)
  os.sched_setaffinity(0, {mine[0]})                                       # the script inherits it
  try:
    code, out = proof_repo.run("world1")
  finally:
    os.sched_setaffinity(0, before)
  assert code == 0 and f"quiet before timing steps: yes (CPUs {mine[0]} busy 3.0 % over 0 s, limit 25 %; busiest of them 3.0 %, limit 50 %)" in out, out


def test_one_busy_cpu_of_its_own_stops_the_proof_though_the_mean_is_low(proof_repo, monkeypatch):
  monkeypatch.delenv("PROOF_ALLOW_LOADED", raising=False)
  mine = sorted(os.sched_getaffinity(0))
  assert len(mine) >= 4, "this test needs four CPUs"
  four = mine[:4]
  proof_repo.busy({four[0]: 100, **{c: 0 for c in four[1:]}})              # mean of the four: 25 %, not over the limit of the mean
  before = os.sched_getaffinity(0)
  os.sched_setaffinity(0, set(four))
  try:
    code, out = proof_repo.run("world1")
  finally:
    os.sched_setaffinity(0, before)
  assert code == 5 and out.rstrip().endswith(f"PROOF REFUSED {proof_repo.head} load"), out
  assert "busy 25.0 % over 0 s, limit 25 %; busiest of them 100.0 %, limit 50 %" in out, out


def all_steps_pass(proof_repo):
  """The stand-ins made good enough for a run of EVERY step: a baseline entry for each counted set and the counts of the two other programs."""
  one = {"min_tests": 1, "files": []}
  sets = {n: one for n in ("rf", "link", "release", "isolation", "world1", "world2")}
  sets["full"] = {"min_tests": len(WORLD_FILES) + len(OTHER_FILES), "files": []}
  write(proof_repo.repo / "tools/sidepod_proof_baseline.json", json.dumps({**sets, "clink": one, "gate": one}))
  write(proof_repo.ctl / "fake.py", FAKE + 'print("LINK_CPP tests 1")\nprint("1 of 1 behave as expected")\n')
  subprocess.run([*GIT, "commit", "-q", "-am", "every set"], cwd=proof_repo.repo, check=True)
  proof_repo.head = subprocess.run(["git", "rev-parse", "--short=10", "HEAD"], cwd=proof_repo.repo, check=True, capture_output=True, text=True).stdout.strip()
  proof_repo.out = proof_repo.proofs / f"proof_{proof_repo.head}.txt"
  subprocess.run([*GIT, "update-ref", "refs/remotes/origin/dev", "HEAD"], cwd=proof_repo.repo, check=True)   # the dry build's FORK_BASE
  (proof_repo.ctl / "records.json").write_text(json.dumps({"pods": 3, "branch": 2, "nofilter": 1, "grey": 1}))


@pytest.mark.parametrize("share,word,status", [(0, "PASS", 0), (90, "LOADED", 6)])
def test_a_run_of_every_step_on_busy_cpus_does_not_end_in_pass(proof_repo, monkeypatch, share, word, status):
  monkeypatch.setenv("PROOF_ALLOW_LOADED", "1")                            # set in both: on quiet CPUs it changes nothing
  all_steps_pass(proof_repo)
  proof_repo.busy({c: share for c in os.sched_getaffinity(0)})
  code, out = proof_repo.run("")
  assert out.rstrip().splitlines()[-1] == f"PROOF {word} {proof_repo.head}" and code == status, out
  assert ("run because PROOF_ALLOW_LOADED=1" in out) == bool(share), out
