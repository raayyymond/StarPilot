"""A miniature SOURCE repository (a temp dir, no real build needed) and the loaders of the release tooling, for the release-content tests.

`make_source(path, extra=...)` writes a git repo with the real release switch, the real files that read development variables, a stand-in for every
kind of content a release must lose (tests, examples, test ABI, stale message-library products) and tags it `sidepod-v0.0.1` after three commits.
"""
import importlib.util
import os
import subprocess
from pathlib import Path

from openpilot.common.basedir import BASEDIR

S = "openpilot/starpilot/sidepod"
REPO = Path(BASEDIR)
TOOLS = REPO / "tools/release"
ID = {"GIT_COMMITTER_NAME": "t", "GIT_COMMITTER_EMAIL": "t@example.com", "GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@example.com"}
REAL = [f"{S}/podcal/lane_range.py", f"{S}/release.py", f"{S}/limits.py", f"{S}/supervisor.py", f"{S}/isolation_guard.py", f"{S}/podlog/paths.py", "openpilot/common/prebuilt_manifest.py"]
STALE_A = ["msgq_repo/libmsgq.a", "msgq_repo/libvisionipc.a"]
STALE_SO = ["msgq_repo/msgq/_ipc.so", "msgq_repo/msgq/visionipc/_visionipc.so"]
STALE = STALE_A + STALE_SO
ELF = b"\x7fELF\x02\x01\x01" + b"\x00" * 9 + b"\x03\x00\xb7\x00" + b" aarch64"
ELF_X86 = b"\x7fELF\x02\x01\x01" + b"\x00" * 9 + b"\x03\x00\x3e\x00" + b" x86"


def load(name):
  spec = importlib.util.spec_from_file_location(f"r8_{name}", TOOLS / f"{name}.py")
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


def git(cwd, *a):
  return subprocess.run(["git", "-C", str(cwd), *a], check=True, capture_output=True, text=True, env={**os.environ, **ID}).stdout.strip()


def write(root, rel, text="x\n"):
  p = Path(root) / rel
  p.parent.mkdir(parents=True, exist_ok=True)
  p.write_bytes(text if isinstance(text, bytes) else text.encode())
  return p


MINI = {
  f"{S}/__init__.py": "",
  f"{S}/podlinkd/main.cc": 'int main(){ const char* marker = getenv(pod_isolation_gen::kEnv); return marker != 0; }\n',
  f"{S}/podlinkd/link.cc": "int x;\n",
  f"{S}/track/native/src/testapi.cpp": '#ifdef PODTRACK_TEST_API\nTAPI int pt_test_leaf(int x) { return x; }\n#endif\n',
  f"{S}/link/podlink.h": "enum { PL_MSG_EXPERIMENTAL_FIRST = 0x7000 };\n",
  f"{S}/link/tests/t.cpp": 'const char* e = getenv("PL_VECTORS");\n',
  f"{S}/tests/__init__.py": "",
  f"{S}/tests/test_foo.py": "def test_x(): pass\n",
  f"{S}/tests/isolation/__init__.py": "",
  f"{S}/tests/isolation/release_markers.py": "DEVICE_BINARIES = []\n",
  f"{S}/tests/isolation/conftest.py": 'import os\nX = os.environ.get("SIDEPOD_DEVICE_RELEASE")\n',
  f"{S}/tests/isolation/device_release/test_device_release.py": 'import os\nX = os.environ.get("SIDEPOD_DEVICE_RELEASE")\n',
  f"{S}/tests/isolation/helpers/h.py": "y = 1\n",
  f"{S}/examples/dev_rig_left.json": "{}\n",
  "openpilot/common/version.h": '#define COMMA_VERSION "0.0.1"\n',
  "SConstruct": "# mini\n",
}


def make_source(path, extra=None, stale=False, late=None):
  path = Path(path)
  path.mkdir(parents=True, exist_ok=True)
  for rel in REAL:
    write(path, rel, (REPO / rel).read_bytes())
  for rel, text in {**MINI, **(extra or {})}.items():
    write(path, rel, text)
  for rel in STALE if stale else ():
    write(path, rel, b"\x00stale aarch64 product")
  git(path, "init", "-q", "-b", "sidepod")
  git(path, "add", "-f", ".")
  git(path, "commit", "-q", "-m", "one")
  for i in (2, 3):
    write(path, f"{S}/history{i}.txt", f"{i}\n")
    for rel, text in (late or {}).items() if i == 2 else ():
      write(path, rel, text)
    git(path, "add", "-f", ".")
    git(path, "commit", "-q", "-m", f"c{i}")
  git(path, "tag", "sidepod-v0.0.1")
  return path


def build(source, out, *extra, journal=None):
  """Run the builder in-process (dry); returns its exit code."""
  b = load("build_sidepod_release")
  args = ["--dry", "--source", str(source), "--tag", "sidepod-v0.0.1", "--out", str(out), "--build-id", "test-build", "--fork-base", "sidepod-v0.0.1~2", *extra]
  if journal:
    args += ["--journal", str(journal)]
  return b.main(args)
