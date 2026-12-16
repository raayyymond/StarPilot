"""World helper (review rpl4 item 2): records the pod stack's process ancestry over the WHOLE run, independently of any logged row.

usage: procwatch.py <out.json> <stop file>

Every 10 ms it reads /proc (the world's own PID namespace): a process whose command line names `sidepod.supervisor` is a supervisor instance (every
instance that ever runs is found, restarts included); every process that descends from an instance is recorded with its start time, the first time
it is seen, and stays recorded whatever happens to its parent (an orphan whose supervisor died, a child whose parent is a zombie, a process of
which only the grandchild row would be logged). Descent is followed through the live parent links and through the recorded pids, so a child of a
recorded process that appears after its parent was reparented is recorded too. Written at the stop file's appearance (and every 2 s):
`{"supervisors": [{pid, start}], "descendants": [{pid, start, ppid, comm, root}]}`, `start` in clock ticks as procLog reports it (startTime * 100).
Test harness only: no stock file is touched; it carries no pod marker and its own row is the same in every world.
"""
import json
import os
import sys
import time

from supclass import is_supervisor              # the script's own folder is sys.path[0], in the world's copy of the helpers too

out, stop = sys.argv[1], sys.argv[2]
known: dict[int, dict] = {}                     # pid -> record of a recorded descendant (or supervisor instance)
sups: dict[int, int] = {}                       # pid -> start of every supervisor instance seen
cmd_cache: dict[tuple[int, int], bool] = {}


def table():
  rows = {}
  for name in os.listdir("/proc"):
    if not name.isdigit():
      continue
    try:
      with open(f"/proc/{name}/stat", "rb") as f:
        raw = f.read()
    except OSError:
      continue
    try:
      rest = raw[raw.rindex(b")") + 1:].split()
      rows[int(name)] = (raw[raw.index(b"(") + 1:raw.rindex(b")")].decode(errors="replace"), int(rest[1]), int(rest[19]), rest[0].decode())
    except (ValueError, IndexError):
      continue
  return rows


def same_cmd_as_parent(pid: int, ppid: int) -> bool:
  """True when the process shows exactly its parent's (non-empty) command line: it was sampled between fork and exec."""
  try:
    with open(f"/proc/{pid}/cmdline", "rb") as f, open(f"/proc/{ppid}/cmdline", "rb") as g:
      a = f.read()
      return bool(a) and a == g.read()
  except OSError:
    return False


def names_supervisor(pid: int) -> bool:
  with open(f"/proc/{pid}/cmdline", "rb") as f:
    return b"sidepod.supervisor" in f.read()


def dump():
  tmp = out + ".tmp"
  with open(tmp, "w") as f:
    json.dump({"supervisors": [{"pid": p, "start": s} for p, s in sups.items()],
               "descendants": [{"pid": p, **rec} for p, rec in known.items()]}, f)
  os.replace(tmp, out)


last = 0.0
while True:
  rows = table()
  for pid, (comm, ppid, start, state) in rows.items():
    if pid in known and known[pid]["start"] != start:
      del known[pid]                            # the pid was reused by another process
    if is_supervisor(pid, start, ppid, state, sups, cmd_cache, names_supervisor, same_cmd_as_parent) and sups.get(pid) != start:
      sups[pid] = start
      known[pid] = {"start": start, "ppid": ppid, "comm": comm, "root": pid}
  grew = True
  while grew:                                   # transitive closure over the live parent links
    grew = False
    for pid, (comm, ppid, start, state) in rows.items():
      if pid not in known and ppid in known and start >= known[ppid]["start"]:
        known[pid] = {"start": start, "ppid": ppid, "comm": comm, "comms": [comm], "root": known[ppid]["root"]}
        grew = True
  for pid, (comm, ppid, start, state) in rows.items():
    rec = known.get(pid)
    if rec is not None and rec["start"] == start and comm not in rec.setdefault("comms", [rec["comm"]]):
      rec["comms"].append(comm)                 # a child is first seen between fork and exec under its parent's name: every name it has is kept
  now = time.monotonic()
  if os.path.exists(stop):
    dump()
    break
  if now - last > 2.0:
    dump()
    last = now
  time.sleep(0.01)
