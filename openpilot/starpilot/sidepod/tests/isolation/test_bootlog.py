"""The real `bootlog` binary on pod-bearing journal, launch log and pstore (design P4 / M10): no forbidden token in any of the three fields of the boot
message, stock canaries kept. One test per field so a missing scrub on one field is caught by name (mutations M10a-c)."""
import os
import subprocess
from pathlib import Path

import pytest
import zstandard as zstd

from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.sidepod.tests.isolation import hostbin, scan
from openpilot.starpilot.sidepod.tests.isolation.tokens import STOCK_CANARY
from openpilot.starpilot.sidepod.tests.isolation.world import World

CORPUS = Path(__file__).parent / "corpus"


@pytest.fixture(scope="module")
def boot(tmp_path_factory):
  from openpilot.cereal import log
  from openpilot.common.prefix import OpenpilotPrefix
  tmp = tmp_path_factory.mktemp("bootlog")
  binary = hostbin.loggerd_binaries(("loggerd", "bootlog"))["bootlog"]
  with OpenpilotPrefix():
    os.environ["PARAMS_ROOT"], os.environ["LOG_ROOT"] = str(tmp / "params"), str(tmp / "realdata")
    journal = "".join(World._corpus_input(n, True) for n in ("attach_hub_hs.txt", "attach_ss.txt", "reset_and_two_pods.txt", "crash_lines.txt", "nopod_ring_start.txt", "after_pod_session_without_disconnect.txt", "clean.txt"))
    journal += f"[   99.000] comma stock[1]: {STOCK_CANARY}journal\n"
    (tmp / "journal.txt").write_text(journal)
    fake = tmp / "fake"
    fake.mkdir()
    (fake / "journalctl").write_text(f"#!/bin/sh\ncat {tmp}/journal.txt\n")
    (fake / "journalctl").chmod(0o755)
    pstore = tmp / "pstore"
    pstore.mkdir()
    (pstore / "console-ramoops-0").write_text(World._corpus_input("pstore_mid.txt", True) + f"stock kernel line {STOCK_CANARY}pstore\n")
    launch = World._corpus_input("launch_log.txt", True) + f"\n{STOCK_CANARY}launch\n"
    Path("/tmp/launch_log").write_text(launch)
    cwd = tmp / "openpilot/system/loggerd"
    cwd.mkdir(parents=True)
    subprocess.run([str(binary)], cwd=cwd, env={**os.environ, "PATH": f"{fake}:{os.environ['PATH']}", "PSTORE_PATH": str(pstore)}, check=True,
                   stdout=subprocess.DEVNULL, timeout=120)
    path = next(p for p in (tmp / "realdata/boot").glob("*.zst") if not p.name.startswith("."))
    with zstd.ZstdDecompressor().stream_reader(path.read_bytes()) as r:
      events = list(log.Event.read_multiple_bytes(r.read()))
  boot_msg = next(e for e in events if e.which() == "boot").boot
  return {"journal": bytes(boot_msg.commands.entries[0].value).decode(), "launch": boot_msg.launchLog,
          "pstore": "".join(bytes(e.value).decode() for e in boot_msg.pstore.entries)}


@pytest.mark.parametrize("field", ["journal", "launch", "pstore"])
def test_bootlog_field_has_no_forbidden_token_and_keeps_the_stock_canary(boot, field):
  hits = scan.find_tokens({field: boot[field].encode()})
  assert hits == [], hits
  assert f"{STOCK_CANARY}{field}" in boot[field]
