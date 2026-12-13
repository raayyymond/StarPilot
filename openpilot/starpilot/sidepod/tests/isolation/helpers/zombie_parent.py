"""A parent that does not reap: starts a child, kills it with SIGSEGV (a crash) and keeps the zombie. argv: mode, status file. mode `pod`: the parent
runs with the marker (it stands for the pod supervisor); mode `named`: the child is a copy of sleep called podlinkd; else a plain sleep.
Writes the child's pid when it is a zombie, then sleeps until killed."""
import os
import shutil
import signal
import subprocess
import sys
import time

mode, status = sys.argv[1], sys.argv[2]
exe = "/bin/sleep"
if mode == "named":
  exe = os.path.join(os.path.dirname(status), "podlinkd")
  shutil.copy("/bin/sleep", exe)
child = subprocess.Popen([exe, "100"])
time.sleep(0.2)
os.kill(child.pid, signal.SIGSEGV)
while open(f"/proc/{child.pid}/stat").read().rpartition(")")[2].split()[0] != "Z":
  time.sleep(0.02)
with open(status, "w") as f:
  f.write(str(child.pid))
time.sleep(60)
