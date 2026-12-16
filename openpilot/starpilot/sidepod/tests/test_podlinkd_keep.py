"""Evidence on failure: a daemon that was killed leaves its log and the signal that killed it in a kept folder.
No real daemon and no pod: the 'daemon' is a shell script that sleeps."""
import os
import signal
import stat
import time

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import Bench


def test_a_killed_daemon_leaves_its_log_and_its_signal_in_the_kept_folder(tmp_path, monkeypatch):
  keep = tmp_path / "kept"
  monkeypatch.setenv("SIDEPOD_TEST_KEEP", str(keep))
  fake = tmp_path / "fakedaemon.sh"
  fake.write_text("#!/bin/sh\necho started-and-waiting\nexec sleep 60\n")
  fake.chmod(fake.stat().st_mode | stat.S_IEXEC)
  b = Bench(str(fake), "/nonexistent-fakepod")
  try:
    b.start()
    time.sleep(0.5)
    os.kill(b.daemon.proc.pid, signal.SIGKILL)        # not from the daemon's own stop(): it died on its own
    b.daemon.proc.wait()
    assert b.daemon.died_unexpectedly()
    dest = b.keep_evidence("unit test")
    assert dest.parent == keep
    assert "started-and-waiting" in (dest / "daemon.log").read_text()
    st = (dest / "status.txt").read_text()
    assert "SIGKILL" in st and "reason: unit test" in st
  finally:
    b.close()
