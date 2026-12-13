"""World helper (review rpl4 item 2): plants the three process shapes that the procLog compare by parent chain could not see, so that the ancestry
sampler (procwatch.py) and the check built on it have positive controls. Started with SIDEPOD_PROC=1 like the pod stack (the real row filter hides
all of it; the world with the filter removed must show it).

usage: podplant.py launcher <dir>        (the driver; every process writes `<dir>/<role>.pid`)
       podplant.py instance <dir> <n> sidepod.supervisor     (a stand-in for a supervisor instance: its command line names the supervisor)
       podplant.py child <dir>           (child of instance 1)

Timeline (about 7 s): instance 1 starts a child C1, C1 starts a transient grandchild G1 (a copy of sleep named podplant_g1, 4.5 s) and a grandchild
G2 that crashes (SIGSEGV) and stays a ZOMBIE while C1 lives; instance 1 is killed at 1.2 s (C1 and G1 are orphans, their parent row is gone), instance 2
(the RESTARTED supervisor) starts, and starts C2 (a copy of sleep named podplant_c2, 4.5 s). The pids that a world's procLog must not list: g1, g2, c2
(and c1, i1, i2 themselves).
"""
import os
import shutil
import signal
import subprocess
import sys
import time

mode, outdir = sys.argv[1], sys.argv[2]


def mark(role: str, pid: int):
  with open(os.path.join(outdir, role + ".pid"), "w") as f:
    f.write(str(pid))


def named_sleep(name: str) -> str:
  exe = os.path.join(outdir, name)
  if not os.path.exists(exe):
    shutil.copy("/bin/sleep", exe)
  return exe


if mode == "launcher":
  me = [sys.executable, os.path.abspath(__file__)]
  i1 = subprocess.Popen([*me, "instance", outdir, "1", "sidepod.supervisor"])
  time.sleep(1.2)
  i1.kill()
  i1.wait()
  i2 = subprocess.Popen([*me, "instance", outdir, "2", "sidepod.supervisor"])
  time.sleep(5.7)
  i2.terminate()
  i2.wait()
elif mode == "instance":
  n = sys.argv[3]
  mark("i" + n, os.getpid())
  if n == "1":
    subprocess.Popen([sys.executable, os.path.abspath(__file__), "child", outdir])
    time.sleep(30)
  else:
    c2 = subprocess.Popen([named_sleep("podplant_c2"), "4.5"])
    mark("c2", c2.pid)
    time.sleep(30)
elif mode == "child":
  mark("c1", os.getpid())
  g1 = subprocess.Popen([named_sleep("podplant_g1"), "4.5"])
  mark("g1", g1.pid)
  g2 = subprocess.Popen([named_sleep("podplant_g2"), "100"])
  time.sleep(0.2)
  os.kill(g2.pid, signal.SIGSEGV)
  while open(f"/proc/{g2.pid}/stat").read().rpartition(")")[2].split()[0] != "Z":
    time.sleep(0.02)
  mark("g2", g2.pid)                               # not reaped: a zombie until this process ends
  time.sleep(5.0)
